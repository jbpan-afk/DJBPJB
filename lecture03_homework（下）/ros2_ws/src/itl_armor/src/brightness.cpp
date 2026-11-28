#include "itl_armor/brightness.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

#include <opencv2/imgproc.hpp>

namespace itl_armor
{

std::string to_string(ThresholdMethod m)
{
  switch (m) {
    case ThresholdMethod::Otsu: return "otsu";
    case ThresholdMethod::Gap: return "gap";
    case ThresholdMethod::Percentile: return "percentile";
    case ThresholdMethod::Fixed: return "fixed";
    default: return "unknown";
  }
}

namespace
{

// 直方图 + 累积分布，一次统计同时支撑三种策略。
// 为什么不在函数里各自算一遍：1280×960 走一遍就是 120 万像素，
// 三种策略各扫一遍既慢又容易算出不一致的结果（调参时最怕这个）。
struct Histogram
{
  std::array<double, 256> pdf{};
  std::array<double, 256> cdf{};
  double total = 0.0;

  static Histogram build(const cv::Mat & gray)
  {
    Histogram h;
    // 整图逐像素累加建直方图。
    //
    // ---- 这里试过降采样，被数据否掉了 ----
    // 为了省时间，改过「隔行隔列取样（stride = 2）」，把这一项从 1.8 ms 压到 0.5 ms。
    // 但 Gap 策略判的是「亮端那十几级的形状」，而远景目标的像素总共只有两百来个：
    // 降采样后 218 那一桶从十几个像素掉到 0，噪声桶 225 却还剩 4 个 ——
    // 直方图的「形状」在小目标场景下直接变了，阈值被噪点顶到 225，灯条被削成 3×9 碎片。
    // 而且这是**成片**的失败：2 m 内全对，3 m 起全漏，看起来像「灯条太小」而不是「采样不够」。
    // 结论：直方图必须基于全图。要省时间就去省别的（见 detector.cpp 的形态学与轮廓部分），
    // 不能省统计量 —— 这一条踩过一次，别再改回去。
    //
    // 参考数据（1280×960）：全图逐像素累加 1.83 ms、cv::calcHist 1.84 ms、
    // cv::threshold(OTSU) 0.61 ms。手写比 calcHist 略快（calcHist 走通用路径，要处理
    // 多通道/非均匀分箱/mask），所以保留手写版本。
    std::array<std::uint32_t, 256> counts{};
    for (int y = 0; y < gray.rows; ++y) {
      const uchar * row = gray.ptr<uchar>(y);
      for (int x = 0; x < gray.cols; ++x) {
        ++counts[row[x]];
      }
    }
    double acc = 0.0;
    for (int v = 0; v < 256; ++v) {
      const double n = static_cast<double>(counts[static_cast<std::size_t>(v)]);
      h.pdf[static_cast<std::size_t>(v)] = n;
      acc += n;
      h.cdf[static_cast<std::size_t>(v)] = acc;
    }
    h.total = acc;
    return h;
  }

  // 第 p 百分位：返回满足「累积像素 >= total × p/100」的最小灰度。
  int percentile(double p) const
  {
    if (total <= 0.0) {
      return 0;
    }
    const double target = total * std::clamp(p, 0.0, 100.0) / 100.0;
    for (int v = 0; v < 256; ++v) {
      if (cdf[static_cast<std::size_t>(v)] >= target) {
        return v;
      }
    }
    return 255;
  }

  // 「最亮簇」的下边界：从 255 往下扫，找到真正由灯条构成的那一段，取中点当阈值。
  //
  // ---- 这段代码的来历（实测踩出来的，别凭直觉改） ----
  //
  // 版本 1：「从 255 往下第一个有像素的灰度」算簇顶，簇底是下方空档的上沿，取中点。
  //   问题：4 m 外一根灯条在通道差图上只有 189～218（约 250 个像素），而 225 处有
  //   **一个** 噪声像素。簇顶被判成 225、簇底 189、中点 205 —— 灯条被削掉一半，
  //   轮廓缩成 3×9（面积 16 < min_area 20），整块板在灯条筛选这一步就消失了。
  //   表象是「近的全对、3 m 起全漏」，极易被误诊成「灯条太小，该调 min_area」，
  //   而调 min_area 只会放进更多噪声，越调越糟。
  //
  // 版本 2（当前）：从顶端向下累计像素质量，攒到「亮端总质量的 cluster_top_frac」
  //   才停，停下的那个灰度就是簇顶。理由：
  //     · 孤立噪点只贡献 1～2 个像素，攒不到 1%，天然被忽略；
  //     · 而灯条顶部那几只像素本来就是真实存在的、只是稍暗的边界（边缘插值、
  //       抗锯齿、镜头渐晕），它们确实该算进灯条，不能像版本 1 那样被一刀切掉 ——
  //       这也正是版本 2 比「要求桶够大且下面连续有像素」那套判据更合适的地方：
  //       那套判据要求某一桶单独就够大，对 4 m 外只有 200 来个像素的灯条过于苛刻，
  //       实测会让 42 张矩阵图里的 20 张直接失败。
  //
  // 版本 2 的失败模式（已想过）：画面里只有几个噪点、根本没有灯条时，
  //   质量全部来自噪点，簇顶会落在噪点里，阈值偏低 —— 但此时背景本身就在
  //   那个灰度区间，二值化后得到的是一堆零散小斑，会被 min_area / 长宽比 / 凸度
  //   联手挡掉，不会凭空造出装甲板。这一点和「Gap 找不到空档时返回 -1 退回 Otsu」互补。
  int brightest_cluster_split(int gap_width, int min_pixels,
    double cluster_top_frac, double cluster_top_min_px) const
  {
    // ---- 亮端行程：从顶端往下，被第一段空档切断 ----
    int run_top = -1;
    for (int v = 255; v > 0; --v) {
      if (pdf[static_cast<std::size_t>(v)] >= min_pixels) {
        run_top = v;
        break;
      }
    }
    if (run_top <= 0) {
      // 整幅图一个像素都没有（全黑）：阈值给 0，让后面什么都不入选。
      // 这是正确行为 —— brightness.hpp 里说过，全黑图不该凭空造目标。
      return 0;
    }
    int run_bottom = run_top;
    for (int v = run_top - 1; v > 0; --v) {
      if (pdf[static_cast<std::size_t>(v)] >= min_pixels) {
        run_bottom = v;
      } else if (run_bottom - v >= gap_width) {
        break;   // 撞上空档：行程到此为止
      }
    }
    double run_mass = 0.0;
    for (int v = run_bottom; v <= run_top; ++v) {
      run_mass += pdf[static_cast<std::size_t>(v)];
    }
    // 簇顶判据：攒够「亮端总像素的 cluster_top_frac」，但同时至少要有 cluster_top_min_px 个像素。
    //
    // 为什么要有绝对下限：比例判据在**小目标**上会失效。
    // 一根远景灯条总共可能只有 200 来个像素，1% 就是 2 个像素 ——
    // 于是簇顶停在最亮的那一级（218），簇底在 200，中点 208，
    // 而灯条真正的亮度分布是 150～218 的一段斜坡，阈值 208 把大半根灯条切掉，
    // 剩下 10×2 的一小截，两根灯条量出来的长度一个 19 一个 12（差 7 px），
    // 配对时被「长度差」拒掉 —— 表象是「这块板莫名其妙地漏了」。
    //
    // 推 12 是怎么来的：实测远景灯条整根约 200～400 个像素（16 px 高 × 2 px 宽 × 光晕），
    // 取 12 相当于「至少攒到一根半灯条宽度的像素」才认簇顶，太小会被单个噪点带偏，
    // 太大会把暗边缘也算进来、阈值掉到噪声地板上。
    const double mass_threshold = std::max(
        std::max(static_cast<double>(min_pixels), cluster_top_min_px),
        run_mass * std::clamp(cluster_top_frac, 0.0, 1.0));

    // ---- 从顶端向下累计，攒够 mass_threshold 的那个灰度就是簇顶 ----
    double acc = 0.0;
    int cluster_top = run_top;
    for (int v = run_top; v >= run_bottom; --v) {
      acc += pdf[static_cast<std::size_t>(v)];
      cluster_top = v;
      if (acc >= mass_threshold) {
        break;
      }
    }

    // ---- 簇底：从簇顶继续往下，攒够「整段的 85%」或撞上空档就停 ----
    // 用 85% 而不是 100%：长尾里有零星噪点，追到 100% 会把簇底一路拖到噪声地板，
    // 阈值跟着掉进噪声里。留 15% 的长尾不管，灯条已经完整，阈值也站得住。
    int cluster_bottom = cluster_top;
    for (int v = cluster_top - 1; v >= run_bottom; --v) {
      acc += pdf[static_cast<std::size_t>(v)];
      cluster_bottom = v;
      if (acc >= run_mass * 0.85) {
        break;
      }
    }

    // 阈值取「簇底 + 簇顶」的中点 —— 取中点而不是簇底，是为了让阈值离两边都远一点：
    // 贴着簇底时，一两个噪点漂移就会跨过阈值，造成逐帧抖动。
    const int split = (cluster_top + cluster_bottom) / 2;
    if (split <= 0) {
      return 0;
    }
    // 饱和情形：簇顶顶到 250 以上，说明灯条像素已经打满（mock 源画的是纯 (0,0,255)，
    // R−B 恒为 255）。这时中点和簇顶几乎重合，等于把灯条自己削掉一半，
    // 反而要往下退 5% 落到边缘斜坡上。
    if (cluster_top >= 250) {
      return std::min(static_cast<int>(cluster_top * 0.95f), split);
    }

    // ---- 最后一道保险：阈值必须严格低于亮端峰值，而且留出比例余量 ----
    //
    // 这是实测里最阴的一个坑：远景灯条经过模糊、插值和一点点过曝之后，
    // 通道差的**最大值**可能只有 220 左右。而簇顶恰好也是 220 时，
    // 中点算出来就是 220 —— 阈值等于峰值，`gray > 220` 一个像素都选不上，
    // 整根灯条凭空消失，而且日志上看不出任何异常（轮廓数 0，不像「阈值太高」，
    // 更像「画面里没有灯条」）。
    //
    // 修法：上限压到 「簇顶 − max(2, 簇顶 × 5%)」。
    //   5% 是实测出来的：小于 3% 时弱光条（峰值 200 上下）仍然会被削到只剩零星像素；
    //   大于 8% 时会把灯条的暗边也放进来，低阈值场景下噪声跟着涨。
    // 这个约束和上面的饱和分支方向一致（都是「别贴着簇顶走」），可以放心叠加取 min。
    const int safe_cap = cluster_top - std::max(2, static_cast<int>(cluster_top * 0.05f));
    return std::max(1, std::min(split, safe_cap));
  }

  // 调试专用：把「亮端 / 簇顶 / 簇底 / 阈值」打在 stderr 上，定位「阈值为什么是这个数」。
  // 只在 ITL_GAP_TRACE 环境变量存在时被调用。
  void trace(int gap_width, int min_pixels, double cluster_top_frac,
    double cluster_top_min_px) const
  {
    const int split = brightest_cluster_split(gap_width, min_pixels, cluster_top_frac,
        cluster_top_min_px);
    int run_top = -1;
    for (int v = 255; v > 0; --v) {
      if (pdf[static_cast<std::size_t>(v)] >= min_pixels) { run_top = v; break; }
    }
    std::fprintf(stderr, "[gap] 亮端=%d 阈值=%d  顶端 12 桶：", run_top, split);
    for (int v = run_top; v > run_top - 12 && v >= 0; --v) {
      std::fprintf(stderr, "%d:%d ", v, static_cast<int>(pdf[static_cast<std::size_t>(v)]));
    }
    std::fprintf(stderr, "\n");
  }
};

}  // namespace

ThresholdReport estimate_threshold(const cv::Mat & gray_diff, const ThresholdParams & p)
{
  if (gray_diff.empty()) {
    throw std::invalid_argument("threshold_light：输入灰度图为空");
  }
  if (gray_diff.type() != CV_8UC1) {
    throw std::invalid_argument("threshold_light：只支持 CV_8UC1");
  }

  ThresholdReport report;
  const Histogram h = Histogram::build(gray_diff);

  // 报告字段一律填满：诊断时最想知道的是「这帧本来应该用哪个方法、各方法分别给多少」。
  cv::Mat discarded;
  report.otsu = static_cast<int>(cv::threshold(gray_diff, discarded, 0, 255,
    cv::THRESH_BINARY | cv::THRESH_OTSU));
  report.percentile = h.percentile(p.percentile);
  // 调试：ITL_GAP_TRACE=1 时打印亮端的簇顶/簇底，定位「阈值为什么是这个数」。
  // 生产路径上这个环境变量没人设，开销只有一次 getenv。
  if (std::getenv("ITL_GAP_TRACE") != nullptr) {
    h.trace(std::max(2, p.gap_width), std::max(1, p.gap_min_pixels), p.cluster_top_frac,
      p.cluster_top_min_px);
  }
  report.gap = h.brightest_cluster_split(
    std::max(2, p.gap_width), std::max(1, p.gap_min_pixels), p.cluster_top_frac,
    p.cluster_top_min_px);

  // ---- 固定阈值：直接给，不做任何自适应 ----
  if (p.binary_threshold > 0) {
    report.adaptive = false;
    report.method = ThresholdMethod::Fixed;
    report.used = std::clamp(p.binary_threshold, 1, 255);
    return report;
  }

  // ---- 前景占比：只用于诊断 ----
  // 数「已经足够亮、不可能是噪声」的像素。它决定了画面是近景还是远景，
  // 现场调参时最有用的一条信息：占比掉到 0.05‰ 以下时，灯条只剩几十个像素，
  // 任何阈值策略都救不回来（见 README 第五节的检出边界）。
  // 方法选择本身不依赖它 —— 实测发现近景用 Gap 也比 Otsu 好，理由见下面。
  const std::size_t bright_px = static_cast<std::size_t>(
    cv::countNonZero(gray_diff > p.min_brightness));
  report.foreground_permille = 1000.0 * static_cast<double>(bright_px) / gray_diff.total();

  // ---- 选方法 ----
  // 实测结论（README 第五节有完整表）：只要画面里有明显比背景亮的灯条，
  // Gap 就比 Otsu 好，近景远景都是。原因在于 Otsu 给出的阈值还要乘 rel_threshold
  // （0.35）—— 这个系数原本是「故意压低阈值，宁可多留候选」的设计，
  // 但真实图像里通道差的噪声地板在 50～57，压低之后就落进了噪声里，
  // 被 min_brightness=60 夹住，等于固定阈值 60。实测 1.0 m 处：
  //   阈值 60  → 4 根灯条，其中 2 根是噪声连成的假灯条，评分 0.779
  //   阈值 200 → 2 根灯条，评分 0.921
  // 所以近景用 Otsu 也不是「更好」，只是「碰巧也能检出」。
  //
  // 因此：Gap 给出有效阈值时一律用 Gap；Gap 失效（返回 -1，即整片连通、
  // 找不到空档 —— 通常是画面里根本没有灯条、或者整体过曝）才退回 Otsu，
  // 让 rel_threshold 那套逻辑当兜底。
  ThresholdMethod method = ThresholdMethod::Otsu;
  int candidate = static_cast<int>(report.otsu * p.rel_threshold);

  if (p.auto_use_gap && report.gap > 0) {
    method = ThresholdMethod::Gap;
    candidate = report.gap;
  } else if (p.auto_use_percentile && report.percentile > p.min_brightness) {
    // 分位数只是对照 —— 实测在噪声占 40% 的画面里它会给出 19～44，基本没用。
    // 只有它真的高于 min_brightness 时才认为有信息量（画面整体很亮的情况下）。
    method = ThresholdMethod::Percentile;
    candidate = report.percentile;
  }

  report.method = method;
  report.adaptive = true;
  report.used = std::clamp(candidate, p.min_brightness, p.max_brightness);
  return report;
}

void apply_threshold(const cv::Mat & gray_diff, int threshold, cv::Mat & binary)
{
  if (gray_diff.empty()) {
    throw std::invalid_argument("apply_threshold：输入灰度图为空");
  }
  if (gray_diff.type() != CV_8UC1) {
    throw std::invalid_argument("apply_threshold：只支持 CV_8UC1");
  }
  // 夹到 [1,255]：阈值 0 会让整幅图都入选，那不是「分割」，是「放弃分割」。
  cv::threshold(gray_diff, binary, std::clamp(threshold, 1, 255), 255, cv::THRESH_BINARY);
}

ThresholdReport threshold_light(const cv::Mat & gray_diff, const ThresholdParams & p,
  cv::Mat & binary)
{
  const ThresholdReport report = estimate_threshold(gray_diff, p);
  apply_threshold(gray_diff, report.used, binary);
  return report;
}

}  // namespace itl_armor
