// 不进 ROS 的调参/自测程序。
//
// 用法：
//   test_detector <图片或目录> [选项]
//     --color red|blue         敌方灯条颜色（默认 red）
//     --out  <目录>            保存标注图、掩膜、数字切图（默认 ./out）
//     --thr  <0-255>           固定二值阈值（默认 0 = 自适应）
//     --ratio <r>              大/小装甲板的分界（间距 / 灯条长度，默认取 DetectorParams 的 3.14）
//     --expect <n>             期望找到几块装甲板，用来做自动化验证
//     --expect-size s|l        期望的尺寸类别（配合 --expect 1 用）
//     --min-conf <c>           只统计置信度 ≥ c 的观测（默认 0 = 全要）
//     --otsu-only              禁用「最亮簇」策略，只用 Otsu（复现远景失效用）
//     --ablate <项>            关掉某一项鲁棒性改进，用来测它的单独贡献：
//                              gain | ladder | refine | contrast （可叠加，逗号分隔）
//     --debug                  多存「通道差灰度」「二值掩膜」两张中间图
//     --verbose                打印每个候选轮廓量到的数与拒因（调几何参数时用）
//     --show                   滚动显示标注图（需要图形界面，按任意键切下一张）
//     --bench <n>              同一张图重复检测 n 次，打印平均耗时
//
// 退出码：0 = 全部通过；1 = 有图不满足 --expect；2 = 参数或文件读不了。
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <set>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#ifdef ITL_HAVE_HIGHGUI
#include <opencv2/highgui.hpp>
#endif

#include "itl_armor/detector.hpp"

namespace fs = std::filesystem;

namespace
{

struct Options
{
  std::vector<std::string> inputs;
  std::string out_dir = "out";
  std::string color = "red";
  int threshold = 0;
  float large_ratio = -1.0f;      // <0 表示用默认值
  int expect = -1;                // -1 表示不检查
  std::string expect_size;        // 空表示不检查尺寸类别
  float min_conf = 0.0f;          // 只统计置信度不低于它的观测
  bool debug = false;
  bool show = false;
  bool otsu_only = false;         // 只用 Otsu，禁止切到最亮簇策略（复现「远景失效」用）
  bool verbose = false;           // 打印候选轮廓的逐条拒因
  int bench = 0;
  std::string ablate;             // 关掉某一项改进（对比实验用）
};

void print_usage()
{
  std::cout <<
    "用法: test_detector <图片或目录> [选项]\n"
    "  --color red|blue      敌方灯条颜色（默认 red）\n"
    "  --out <目录>          输出目录（默认 ./out）\n"
    "  --thr <0-255>         固定二值阈值，0 = 自适应（默认 0）\n"
    "  --ratio <r>           大/小装甲板分界（默认 3.14，见 DetectorParams）\n"
    "  --expect <n>          期望的装甲板数量（用于自动化验证）\n"
    "  --expect-size s|l     期望的尺寸类别\n"
    "  --min-conf <c>        只统计置信度 ≥ c 的观测（默认 0）\n"
    "  --otsu-only           禁用最亮簇策略，只用 Otsu（复现远景失效用）\n"
    "  --ablate <项>         关掉某项改进：gain|ladder|refine|contrast（逗号分隔可叠加）\n"
    "  --debug               额外保存通道差灰度图与二值掩膜\n"
    "  --verbose             打印每个候选轮廓量到的数与拒因\n"
    "  --show                滚动显示结果（需要图形界面）\n"
    "  --bench <n>           重复检测 n 次并打印平均耗时\n";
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
    } else if (a == "--color") {
      o.color = need("--color");
    } else if (a == "--thr") {
      o.threshold = std::atoi(need("--thr"));
    } else if (a == "--ratio") {
      o.large_ratio = static_cast<float>(std::atof(need("--ratio")));
    } else if (a == "--expect") {
      o.expect = std::atoi(need("--expect"));
    } else if (a == "--expect-size") {
      o.expect_size = need("--expect-size");
    } else if (a == "--min-conf") {
      o.min_conf = static_cast<float>(std::atof(need("--min-conf")));
    } else if (a == "--ablate") {
      o.ablate = need("--ablate");
    } else if (a == "--otsu-only") {
      o.otsu_only = true;
    } else if (a == "--debug") {
      o.debug = true;
    } else if (a == "--verbose") {
      o.verbose = true;
    } else if (a == "--show") {
      o.show = true;
    } else if (a == "--bench") {
      o.bench = std::atoi(need("--bench"));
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

bool is_image(const fs::path & p)
{
  static const std::set<std::string> exts{".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"};
  return exts.count(p.extension().string()) > 0;
}

// 把目录展开成图片列表。排序是为了让每次运行的顺序一致 —— 目录遍历顺序不保证稳定，
// 不排序的话「复现同一个问题」会变成碰运气（第三讲 mock 源里踩过同一个坑）。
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

}  // namespace

int main(int argc, char ** argv)
{
  Options opt;
  if (!parse_args(argc, argv, opt)) {
    print_usage();
    return 2;
  }

  itl_armor::DetectorParams params;
  params.enemy_color = opt.color;
  params.binary_threshold = opt.threshold;
  if (opt.otsu_only) {
    params.auto_use_gap = false;
    params.auto_use_percentile = false;
  }
  if (opt.large_ratio > 0.0f) {
    params.large_armor_spacing_ratio = opt.large_ratio;
  }
  // 消融开关：一次只关一项，用来回答「这条改进到底值不值得留」。
  // 不做消融的话，所有改进加在一起、整体变好，就说不清是哪一条起了作用、哪一条其实是负担。
  for (std::size_t pos = 0; pos < opt.ablate.size();) {
    const std::size_t comma = opt.ablate.find(',', pos);
    const std::string item = opt.ablate.substr(pos,
        comma == std::string::npos ? std::string::npos : comma - pos);
    if (item == "gain") {
      params.auto_gain = false;
    } else if (item == "ladder") {
      params.multi_pass = false;
    } else if (item == "refine") {
      params.refine_extent = false;
    } else if (item == "contrast") {
      params.min_contrast = 0.0f;
    } else if (!item.empty()) {
      std::cerr << "未知的 --ablate 项：" << item << "\n";
      return 2;
    }
    if (comma == std::string::npos) {
      break;
    }
    pos = comma + 1;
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
  for (const auto & file : files) {
    // 读图失败会返回空 Mat。讲义 2.1：空 Mat 不是全黑图，必须在这里挡住，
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
    const double ms =
      std::chrono::duration<double, std::milli>(t1 - t0).count();

    // 置信度门槛：低于门槛的观测不计入「检出」。门槛为 0 时行为与以前一致。
    std::vector<itl_armor::ArmorObservation> kept;
    for (const auto & ob : frame.armors) {
      if (ob.confidence >= opt.min_conf) {
        kept.push_back(ob);
      }
    }

    // ---- 打印一帧的概览 ----
    // 阈值策略、前景占比、跑了几档阈值都打出来：远景时「用的是 Otsu 还是最亮簇」
    // 直接决定成败，而多档阈值的档数决定这一帧付出了多少时间，都要能对上。
    static const char * kMethodNames[] = {"otsu", "gap", "percentile", "fixed"};
    const int mi = (result.threshold_method >= 0 && result.threshold_method <= 3)
      ? result.threshold_method : 0;
    std::cout << "== " << file.filename().string() << "  (" << image.cols << "x" << image.rows
              << ")  阈值=" << result.threshold_used << " [" << kMethodNames[mi] << "]"
              << "（Otsu " << result.threshold_otsu
              << " / 间隙 " << result.threshold_gap
              << " / 分位 " << result.threshold_percentile
              << " / 亮点 " << result.foreground_permille << "‰）"
              << "  档数=" << result.passes_run
              << "  增益=" << frame.gain
              << "  轮廓=" << result.raw_contour_count
              << "  灯条=" << result.light_bars.size()
              << "  装甲板=" << kept.size()
              << "  耗时=" << ms << " ms\n";

    // 逐条拒因：只在 --verbose 时打，正常跑一行都不多。
    // 「轮廓有 2 个、灯条却 0 个」这种最常见的卡点，看这一行就能定位到底是哪条规则在挡。
    if (opt.verbose) {
      std::cout << "   形状拒因：面积 " << result.bars_rejected_area
                << " / 长度 " << result.bars_rejected_length
                << " / 长宽比 " << result.bars_rejected_aspect
                << " / 凸度 " << result.bars_rejected_fill
                << " / 倾角 " << result.bars_rejected_tilt
                << " / 对比度 " << result.bars_rejected_contrast << "\n";
      std::cout << "   配对拒因：角度 " << result.pairs_rejected_angle
                << " / 长度差 " << result.pairs_rejected_length
                << " / 间距 " << result.pairs_rejected_spacing
                << " / 抑制 " << result.pairs_suppressed << "\n";
      // 所有候选轮廓（含被拒的）。这是定位「灯条=1」的唯一办法：
      // 第二个候选是没被切出来，还是被某条规则挡了，只能从这张表里看。
      static const char * kCodes[] = {"通过", "面积", "长度", "长宽比", "凸度", "倾角", "对比度"};
      std::printf("   候选轮廓 %zu 个 [档] (中心) 面积 长 宽 长宽比 凸度 倾角 对比度 → 结论\n",
        result.bar_traces.size());
      for (const auto & t : result.bar_traces) {
        const int ci = (t.code >= 0 && t.code <= 6) ? t.code : 0;
        std::printf("     [%d] (%6.1f,%5.1f) 面积=%5.0f 长=%5.1f 宽=%4.1f 长宽比=%5.1f "
          "凸度=%.2f 倾角=%4.1f 对比度=%5.0f → %s\n",
          t.pass, t.center.x, t.center.y, t.area, t.length, t.width, t.aspect, t.fill_ratio,
          t.tilt_deg, t.contrast, kCodes[ci]);
      }
    }

    if (opt.bench > 0) {
      const auto b0 = std::chrono::steady_clock::now();
      for (int i = 0; i < opt.bench; ++i) {
        (void)detector.detect(image, nullptr);
      }
      const auto b1 = std::chrono::steady_clock::now();
      std::cout << "   bench: " << opt.bench << " 次平均 "
                << std::chrono::duration<double, std::milli>(b1 - b0).count() / opt.bench
                << " ms\n";
    }

    // ---- 打印每一块板（对外观测的所有字段）----
    // 角点也打出来：这是下游（PnP）唯一真正需要的东西，调参时必须能肉眼核对
    // 「四个角点是不是依次落在左上、右上、右下、左下」。
    for (std::size_t i = 0; i < kept.size(); ++i) {
      const auto & ob = kept[i];
      std::printf(
        "   #%zu  %-7s %-7s 置信度=%.3f center=(%.1f, %.1f) 角=%.1f° 间距=%.1f 灯条长=%.1f "
        "间距比=%.3f 对比度=%.0f R-B=%.0f\n",
        i, itl_armor::to_string(ob.size).c_str(), itl_armor::to_string(ob.color).c_str(),
        ob.confidence, ob.center.x, ob.center.y, ob.angle_deg, ob.spacing_px,
        ob.mean_bar_length_px, ob.spacing_ratio, ob.bar_contrast, ob.color_rb);
      if (opt.verbose) {
        std::printf("        角点 TL(%.1f,%.1f) TR(%.1f,%.1f) BR(%.1f,%.1f) BL(%.1f,%.1f)\n",
          ob.corners[0].x, ob.corners[0].y, ob.corners[1].x, ob.corners[1].y,
          ob.corners[2].x, ob.corners[2].y, ob.corners[3].x, ob.corners[3].y);
        std::printf("        证据 几何=%.2f 光度=%.2f 凸度=%.2f 尺寸余量=%.2f 空隙=%.2f\n",
          ob.evidence.geometry, ob.evidence.photometric, ob.evidence.fill,
          ob.evidence.size_margin, ob.evidence.gap);
      }
    }

    // ---- 存图 ----
    const std::string stem = (fs::path(opt.out_dir) / file.stem()).string();
    cv::Mat annotated = image.clone();   // 标注只画在副本上（讲义 2.3）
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

    // ---- 校验 ----
    if (opt.expect >= 0 && static_cast<int>(kept.size()) != opt.expect) {
      std::printf("   [FAIL] 期望 %d 块装甲板，实际 %zu 块\n", opt.expect, kept.size());
      ++failures;
    }
    if (!opt.expect_size.empty() && !kept.empty()) {
      const std::string got = itl_armor::to_string(kept.front().size);
      const std::string want = (opt.expect_size == "l") ? "large" : "small";
      if (got != want) {
        std::printf("   [FAIL] 期望尺寸 %s，实际 %s\n", want.c_str(), got.c_str());
        ++failures;
      }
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

  std::printf("\n共 %zu 张图，失败 %d 项\n", files.size(), failures);
  return failures == 0 ? 0 : 1;
}
