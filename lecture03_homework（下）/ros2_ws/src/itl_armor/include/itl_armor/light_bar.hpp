// 第三步：从二值掩膜里找出「像灯条」的轮廓，并把它整理成有序的旋转矩形。
#pragma once

#include <vector>

#include <opencv2/core.hpp>

#include "itl_armor/types.hpp"

namespace itl_armor
{

struct LightBarParams
{
  // 面积下限。原来 20，现在 8 —— 因为「小目标能不能被选上」本来就不该由面积决定，
  // 而该由「它比周围亮多少」决定（见 min_contrast）。5 m 外一根灯条在掩膜里只有
  // 7×1 个像素，面积 7；用 20 当门槛等于把「远距离」这个维度直接删掉。
  float min_area = 8.0f;
  float max_area_ratio = 0.05f;
  float min_length = 5.0f;
  float min_aspect = 1.5f;
  float max_aspect = 20.0f;
  float min_fill_ratio = 0.45f;
  float max_tilt_deg = 35.0f;

  // 光度校验：灯条内部的通道差均值，必须比它周围一圈高多少。
  //
  // 这一条替代了原来「面积够大才算灯条」的隐含假设。二值掩膜把「有多亮」这件事丢掉了
  // （讲义 3.3：掩膜只保留选中/未选中），于是「面积 8 像素的噪声团」和「面积 8 像素的
  // 远景灯条」在掩膜上完全一样。但回到**灰度**上，两者的区别非常明确：
  //   · 远景灯条：内部 190～210，周围背景 20～60  → 差 130 以上
  //   · 噪声团：内部 65，周围 55                 → 差 10 上下
  // 所以判据放在灰度上，比放在面积上更能区分「真小目标」和「噪声」。
  // 20 这个值的来历：实测远景灯条最小对比度 90+，噪声团最大 15 左右，取中间偏下。
  float min_contrast = 20.0f;

  // 单档阈值允许出现的轮廓数上限，超过就整档丢弃。
  //
  // 为什么需要这条「溢出保护」：阈值一旦落到噪声地板上，1280×960 的二值掩膜里会冒出
  // 一千多个小亮斑（实测失焦 + 1.5 m 斜看那一帧是 1482 个）。这些轮廓**每一个**都要
  // 建掩膜、求分位数、拟合剖面，单帧耗时从 10 ms 涨到 30 ms 以上 —— 已经吃掉了 30 fps
  // 的大半预算，而结果还是错的（配不出一块板）。
  // 与其让算法在错的方向上把预算烧完，不如整档判「不可信」直接丢：
  // 正常帧的轮廓数是 1～10 个，400 这个上限离正常值有两个数量级，不会误伤。
  int max_contours = 400;

  // 灯条长度是否用「灰度剖面的半高宽」重测。
  // 二值化的边界是阈值决定的一条等值线，阈值一动，量出来的长度就跟着动 —— 这正是
  // 「同一个目标在不同光照下间距比会漂」的根源。改成沿长轴取灰度剖面、找半高点，
  // 量到的是**光斑本身的半高宽**，与阈值无关（见 light_bar.cpp 的 fit_bar_extent）。
  bool refine_extent = true;
  // 半高宽测量的可用范围（相对**掩膜**长度）。上下界不对称，原因也是实测算出来的：
  //   · 掩膜长度被形态学膨胀撑长了 2×grow（9 高的核单边 4 px，一共 8 px），
  //     所以半高宽量出来比掩膜短很多是**正常**的 —— 5 m 外掩膜 15 px、真实 8 px。
  //     下界必须放到 0.35 才容得下这种情形（最早写 0.6，把正确的测量全拒了，
  //     退回掩膜值，比值随距离漂 —— 就是「尺寸判错」的来源）。
  //   · 反过来，量出来比掩膜还长说明剖面在半高点之外又亮起来了（旁边紧贴另一根灯条、
  //     或者灯条挨着白色的数字牌），那是错的，必须拒掉。上界 1.3 足够严。
  float extent_min_ratio = 0.35f;
  float extent_max_ratio = 1.3f;
};

// 逐条统计被哪一条形状规则拒掉。
//
// 为什么要把原来的一句 rejected_shape 拆成六个计数器：
//   调参时最常见的问题是「轮廓数明明有 2 个，灯条却只有 0 个」。原来是只知道「被形状筛掉了」，
//   到底是太细（长宽比）、太短（长度）、还是不够实心（凸度），只能靠猜。
//   拆开以后，一次运行就能看出该调哪一个参数 —— 这是本工程实测里省时间最多的一处改动。
struct LightBarStats
{
  int contours = 0;         // findContours 拿到的轮廓数
  int rejected_shape = 0;   // 下面几条里任意一条不满足（= 之和，保留给旧代码取总数）
  int rejected_area = 0;    // 面积 < min_area 或 > 全图 × max_area_ratio
  int rejected_length = 0;  // 长边 < min_length（或短边退化）
  int rejected_aspect = 0;  // 长宽比不在 [min_aspect, max_aspect]
  int rejected_fill = 0;    // 凸度 < min_fill_ratio
  int rejected_tilt = 0;    // 与竖直方向夹角 > max_tilt_deg
  int rejected_contrast = 0;// 灰度对比度 < min_contrast（「像噪声，不像灯条」）
  int refined = 0;          // 成功用半高宽重测了长度的灯条数（诊断用）
  int overflowed = 0;       // 因轮廓数超过 max_contours 被整档丢弃（1 = 这一档作废）
};

// binary → 灯条列表。按「面积从大到小」返回：光晕更亮、轮廓更完整的灯条排在前面，
// 便于上层在多个候选里优先看到大的目标。
// morph_grow：形态学膨胀让灯条在每个方向各长了多少像素（单边），测出的长宽会减掉它。
// 因为「间距 / 灯条长度」是判大/小装甲板的依据，尺寸被膨胀污染会让比值失真。
// 传 (0,0) 就不补偿 —— 单元测试直接喂干净掩膜时这么用。
// gray_diff：通道差灰度图。传进来才能做两件事：光度校验、半高宽重测。
// 传空 Mat 就退回「只看几何」的老行为（单元测试用）。
std::vector<LightBar> find_light_bars(const cv::Mat & binary, const LightBarParams & p,
  LightBarStats * stats = nullptr, const cv::Size & morph_grow = cv::Size(0, 0),
  const cv::Mat & gray_diff = cv::Mat(), std::vector<BarTrace> * traces = nullptr,
  int pass_index = 0);

// 把一个轮廓整理成有序的灯条。单独暴露出来是为了能对单个轮廓做单元测试
// （造一个 8×40 的矩形，检查 length/width/angle/corners 是不是想要的那个样子）。
bool make_light_bar(const cv::Mat & binary, const std::vector<cv::Point> & contour,
  const LightBarParams & p, LightBar & out);

// 同上，但额外告诉调用方「被哪条规则拒了」，用 LightBarStats 的字段名做输出。
// 返回的是 LightBarStats::rejected_* 之一（0 表示通过）。--verbose 用它打印每个轮廓。
// gray_diff 非空时额外做光度校验与半高宽重测。
// trace 非空时把「量到的数 + 拒因」写进去（被拒的候选也写），供 --verbose 排错。
int make_light_bar_verbose(const cv::Mat & binary, const std::vector<cv::Point> & contour,
  const LightBarParams & p, LightBar & out, const cv::Mat & gray_diff = cv::Mat(),
  bool * refined = nullptr, BarTrace * trace = nullptr);

// 四个顶点的排列规则（本工程所有「四角点」都遵守它）：
//   左上、右上、右下、左下 —— 以「x 较小的两点在前、较大的两点在后」为基准，
//   每两点内部再按 y 排序，保证灯条竖直时是 TL、TR、BR、BL。
void order_corners(std::array<cv::Point2f, 4> & pts);

// 把角度归一到 [-90, 90)。atan2 的结果是 (-180, 180]，靠近 180° 的竖直灯条
// 会算成 -179°，两根竖直灯条一个 +178 一个 -179 时角度差会算成 357°，
// 不归一的话「判断是否平行」这一步就会莫名其妙地失败。
float normalize_angle_deg(float deg);

// 两个角度之间的最小夹角（0～90），用于「是否平行」的判断。
float angle_diff_deg(float a, float b);

}  // namespace itl_armor
