// 一次检测里所有数据结构的定义。只依赖 OpenCV 的 core / imgproc，不依赖 ROS ——
// 这样同一套算法既能编进 ROS 2 节点，也能被离线程序直接调用，调参时不用起 ros2、
// 不用接相机（第二讲「算法和通信分开」，讲义 6.1「无状态核心库 + 双入口」）。
//
// ---- 这一版相对上一版的根本改动：特征从「通道差」换成「亮度 + 颜色分类」----
// 上一版按通道差（R−B / B−R）分割。在作业给的离线原图上它撞上了讲义 2.3 明写的那件事：
// 灯条中心是过曝的白芯，R−B 在芯上只有 3～43，真正的颜色差异只在两侧 1～2 像素的
// 红边上（R−B 70，但亮度只有 30）。于是通道差分割出来的是一圈**空心轮廓**，
// 量到的灯条长度比真实值短一半（实测 17.8 px，真实约 26 px），
// 「间距 / 长度」从 2.3 涨到 3.5，小装甲板被判成大装甲板。
//
// 现在的分工是：
//   分割（是不是发光体）  → 亮度 V = max(B,G,R)。自发光灯条无论红蓝都最亮，
//                           过曝白芯也照样是 255，不存在空心问题（讲义 2.2.2）。
//   分类（是哪一方的）    → 通道差 R−B / B−R，在**整根灯条**上求均值。
//                           颜色只用来分类，不承担分割，两个问题解耦。
// 一句话：亮度回答「亮不亮」，颜色回答「什么颜色」，不要让一个特征同时干两件事。
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace itl_armor
{

// ---------------------------------------------------------------------------
// 颜色类别
// ---------------------------------------------------------------------------
// 这里定义在 types.hpp 而不是 observation.hpp：灯条（LightBar）自己就要带颜色，
// 而 LightBar 是最底层的结构，不能反过来依赖「对外输出」那一层。
enum class ArmorColor : std::uint8_t
{
  Unknown = 0,   // 测不出（过曝到纯白、或灯条太暗）—— 是「测不出」，不是「都不是」
  Red = 1,
  Blue = 2,
};

std::string to_string(ArmorColor c);

// ---------------------------------------------------------------------------
// 灯条
// ---------------------------------------------------------------------------
// 装甲板的一根灯条在图像上近似一个细长矩形。用「旋转矩形 + 四个顶点」描述，
// 不直接用 RotatedRect 是因为：
//   1) RotatedRect 的 width/height 谁大谁小随角度变，量「灯条长度」时容易来回判断；
//   2) 后面要按固定顺序排四个顶点（左上、右上、右下、左下），拿来做透视切图。
struct LightBar
{
  cv::Point2f center;       // 灯条中心（图像坐标，列 u = x，行 v = y）
  float length = 0.0f;      // 长边长度（沿灯条方向）
  float width = 0.0f;       // 短边长度（灯条粗细）
  float angle_deg = 0.0f;   // 长边与水平方向的夹角，归一到 [-90, 90)
  float area = 0.0f;        // 轮廓面积（像素）
  float fill_ratio = 0.0f;  // 轮廓面积 / 旋转矩形面积，越小说明形状越不像实心长条
  // 光度：灯条内部的亮度（90 分位，取「亮芯」）和它周围一圈的均值。
  // 这两项是「小目标 vs 噪声」的真正判据 —— 掩膜上看不出两者的区别（讲义 3.3）。
  float inside_mean = 0.0f;
  float surround_mean = 0.0f;
  float contrast = 0.0f;    // inside_mean - surround_mean，> 0 才像灯条

  // 颜色分类结果。来自**这一根灯条自己**的像素，不是启动参数抄过来的。
  // color_rb = R−B 的均值（带符号）：> 0 偏红，< 0 偏蓝，≈ 0 说明是白光（灯管、白纸）。
  ArmorColor color = ArmorColor::Unknown;
  float color_rb = 0.0f;

  // 四个顶点，顺序固定为：左端·上侧、右端·上侧、右端·下侧、左端·下侧
  // （「左端」指 x 较小的一端；灯条竖直时上侧指 y 较小的一侧）。见 light_bar.cpp 的 order_corners()。
  std::array<cv::Point2f, 4> corners{{}};

  // 沿「垂直于灯条方向」的左右方向。灯条竖直时就是 (1, 0)。配对时判断左右关系要用它，
  // 不能用图像 x 轴 —— 装甲板倾斜时，右边那根灯条的中心 x 可能比左边的还小。
  cv::Point2f across_dir() const;

  // 沿灯条长轴的单位向量（与 across_dir 正交）。
  cv::Point2f along_dir() const;
};

// 中间结果的容器。调参时把每一步的画面临时存下来，出问题就能看出是「灯条没找到」
// 还是「找到了但配对失败」（讲义 5.2 的分层排错）。
struct DebugImages
{
  bool enabled = false;
  int max_saved = 3;                    // 一次运行最多存几帧（30 fps 下存满就是几十 MB）
  int saved = 0;
  cv::Mat feature;                      // 亮度特征图 V
  cv::Mat binary;                       // 二值掩膜
  cv::Mat light_bars;                   // 画上灯条与配对结果的图（由调用方决定画在哪张底图上）
};

// ---------------------------------------------------------------------------
// 检测参数
// ---------------------------------------------------------------------------
// 全部集中在结构体里，由调用方（ROS 参数或命令行/YAML）一次性填好传进去。
// 好处是检测函数本身不读全局变量，也不读参数服务器，测试时可以直接换一套参数 ——
// 这也是「无状态核心库」的字面含义：同一份库，换一套参数就能跑离线图和现场画面。
struct DetectorParams
{
  // ---- 1. 颜色：分割不用它，只用来分类 ----
  // 两种颜色同帧一起检：对抗赛里红蓝双方同时在画面里是常态，
  // 启动时锁死一种颜色等于把另一半信息扔掉（作业的离线图就是红蓝同框）。
  bool detect_red = true;
  bool detect_blue = true;
  // |R−B| 均值低于这个数就判为 Unknown（白光），不进配对。
  // 这一条同时挡掉了「白色灯管 / 白纸 / 过曝白斑」：它们形状上可能像灯条，
  // 但颜色上不属于任何一方，本来就配不成一块装甲板。
  float min_color_margin = 15.0f;

  // ---- 2. 分割（在亮度特征 V 上做）----
  // 0 = 自适应阈值（近景 Otsu×rel_threshold，远景用最亮簇间隙，见 brightness.hpp）；
  // >0 = 固定阈值。固定阈值在曝光变化时会整片失效（讲义 2.2.2 的阈值扫描表），
  // 只有在曝光被锁死、环境可控时才建议填固定值。
  int binary_threshold = 0;
  bool auto_use_gap = true;
  bool auto_use_percentile = false;     // 分位数实测会被噪声淹掉，默认只作对照
  int min_brightness = 90;              // 自适应阈值的绝对下限（V 上「像发光体」的地板）
  int max_brightness = 245;             // 自适应阈值的绝对上限
  double rel_threshold = 0.55;          // Otsu 策略：阈值 = Otsu × 这个系数
  double percentile = 99.5;             // 分位数策略：取 V 的第几百分位
  int gap_width = 6;                    // Gap 策略：连续多少个灰度没有像素算「空档」
  double cluster_top_frac = 0.01;       // Gap 策略：从顶端往下累计到这个比例的像素算簇顶
  double cluster_top_min_px = 12.0;     // Gap 策略：簇顶判据的绝对像素下限

  // 形态学核：横向窄、纵向长（竖直矩形），只管竖直方向的断点，不横向粘连两根灯条。
  // 用正方形核（例如 3×3）会把两根灯条之间的间隔一起填上，整块板变成一个团。
  int morph_kernel_h = 3;               // 横向核宽（奇数）
  int morph_kernel_v = 5;               // 纵向核高（奇数）
  bool dilate = true;                   // 先膨胀再闭运算：光晕弱时轮廓会碎，先连上再闭

  // ---- 2.6) 两种形态学假设 ----
  // 同一帧用两种互斥的形态学各切一次，取并集。它们对应两种相反的成像状态：
  //   solid（膨胀 + 闭）：灯条被暗缝/欠曝断成几截，需要「连」；
  //   thin （竖直开运算）：灯条与旁边的数字贴纸/邻板贴得很近，2～3 px 的横向粘连
  //                        需要「断」—— 横向的连通性不是灯条自带的，是光晕带出来的。
  // 只用一种必然在某类目标上失效，而「这一帧属于哪类」事先不知道。用并集把选择权
  // 交给后面的几何/颜色/数字证据 —— 与阈值阶梯是同一个思路：不做裁判，只多给一次机会。
  // 讲义实例：离线原图里那块远处的蓝装甲板，灯条只有 6×13 像素，且与数字「2」的
  // 笔画只隔 2～3 像素；solid 通道里它和数字连成一个 35×33 的团（长宽比 1.1，直接被拒），
  // thin 通道里才分成两根独立的细条。
  bool morph_variants = true;
  // thin 通道的阈值相对基准档要抬高一点：竖直开运算会削掉 1～2 px 的边缘，
  // 同一条灯条在 thin 通道里必须切在更高的等值线上才「长得实」。
  double thin_threshold_gain = 1.10;

  // ---- 3. 灯条筛选 ----
  // 面积/长度下限都取得很小：「是不是灯条」不该用面积判断，而该用「它比周围亮多少」
  // 判断（min_contrast）。用面积当地板，等于把「远距离」这一整段工况删掉 ——
  // 作业离线图里远处那根蓝灯条在掩膜里只有 7×13 个像素。
  float min_area = 20.0f;               // 轮廓面积下限（像素）
  float max_area_ratio = 0.05f;         // 面积上限 = 全图面积 × 这个值，滤掉整片反光
  float min_length = 6.0f;              // 灯条长度下限（像素）
  float min_aspect = 1.8f;              // 长宽比下限（长边 / 短边）
  float max_aspect = 20.0f;             // 长宽比上限
  float min_fill_ratio = 0.55f;         // 凸度：轮廓面积 / 外接旋转矩形面积
  float max_tilt_deg = 35.0f;           // 与竖直方向的最大夹角（超过说明不是竖着的灯条）
  float min_contrast = 60.0f;           // 灯条内部 − 周围 的亮度差下限（光度校验）
  int max_contours_per_pass = 400;      // 单档轮廓数上限，超过整档丢弃（溢出保护）
  bool refine_extent = true;            // 用亮度剖面的半高点重测灯条长度

  // ---- 4. 灯条配对 ----
  float max_angle_diff = 10.0f;         // 两根灯条的角度差上限（度）
  float max_length_diff_ratio = 0.35f;  // 长度差 / 较长者 的上限（相对容差）
  float length_diff_abs_px = 4.0f;      // 长度差的绝对容差（像素），与相对容差任一满足即可
  float min_spacing_ratio = 0.9f;       // 间距 / 平均灯条长度 的下限
  float max_spacing_ratio = 7.0f;       // 间距 / 平均灯条长度 的上限
  float max_y_diff_ratio = 0.30f;       // 两端垂直错位 / 平均灯条长度 的上限
  float min_center_distance = 10.0f;    // 两灯条中心距离下限（像素）

  // ---- 5. 大/小装甲板 ----
  // 判据是「间距 / 平均灯条长度」，两种板的外宽不同、灯条长度相同，比值天然分开。
  // 这个数**不是物理常数，它跟着「长度怎么量」走**：换成亮度剖面半高点测长之后
  // 长度更接近灯条外沿，比值整体下移，所以分界从 3.14 重标定为 2.85（见 README 第三节）。
  float large_armor_spacing_ratio = 2.85f;

  // ---- 6. 内部图案（数字）证据 ----
  // 讲义 3.2(3)：低层几何筛到边界仍有假候选时，应引入与几何**统计独立**的新证据。
  // 这里用的是「两块灯条之间确实有一个亮的、非细长的图案」—— 也就是白色数字。
  // 它一口气挡掉三类最难缠的假候选：
  //   · 场地灯柱（两根竖直亮条，比例不对但形状全对，中间是空的）
  //   · 地面反光的红色亮斑 + 真灯条（同色、平行、间距比也在范围内）
  //   · 同一根灯条断成两截后自己和自己配对
  // 代价是「数字不反光 / 板面全黑」时会漏检 —— 这是有意的取舍：
  // 讲义 1.3 说得很清楚，自瞄场景里错报比漏报贵，筛选宁可在末级收紧。
  // 现场若发现数字确实不亮，把 use_digit_evidence 关掉即可（参数文件里一行）。
  bool use_digit_evidence = true;
  float digit_min_brightness = 120.0f;  // 内部图案的「亮」下限（绝对亮度，V 上）
  float digit_min_contrast = 45.0f;     // 内部图案要比灯条外侧背景亮多少
  float digit_min_area_frac = 0.02f;    // 内部亮块面积 / 装甲板外框面积 的下限
  float digit_max_aspect = 4.0f;        // 内部亮块的长宽比上限（数字是「块」，不是「条」）

  // ---- 7. 冲突消解 ----
  // 部件独占（共用灯条）在 pair_light_bars 里按评分贪心做；这里补一条「外框重叠」抑制，
  // 对应讲义 3.3 的 NMS：两个候选指向同一块物理板子时只留一个。
  float armor_nms_iou = 0.30f;

  // ---- 8. 多档阈值（阈值阶梯）----
  // 一帧只用一档阈值，等于把整帧的成败押在「这一帧的自动阈值恰好合适」上。
  // 做法是把多档阈值的候选**并集**起来再配对（不是选一档），坏档会被后面的几何/颜色
  // 规则挡掉，好候选只是多了一次被看见的机会。
  bool multi_pass = true;
  int ladder_pass_count = 2;            // 常驻档数（1 = 退回单档）
  double ladder_step = 0.88;            // 每档阈值乘这个系数（<1 = 更宽松）
  int ladder_rescue_passes = 1;         // 前面都没检出时，再补几档更宽松的
  double ladder_rescue_step = 0.80;     // 补档的系数

  // ---- 9. 低照度增益 ----
  // 亮度特征整体偏暗（灯条老化、远处、小光圈）时，先按比例放大再统计直方图，
  // 让 min_brightness / max_brightness 这两个**绝对**门槛不要咬在信号上。
  bool auto_gain = true;
  int gain_trigger_gap = 120;           // Gap 分割点低于它就认为信号偏弱
  int gain_target_gap = 170;            // 放大到 Gap 分割点 ≈ 这个值
  double gain_max = 1.6;                // 增益上限（再大就是放大噪声，而不是救信号）

  // ---- 10. 数字区域（只在需要透视切图时用；本周不做数字识别）----
  float number_roi_shrink_y = 0.10f;    // 上下各收进 10%，避开两端的卡扣
  float number_roi_shrink_x = 0.08f;    // 左右各收进 8%，避开灯条边缘的光晕

  // ---- 11. 置信度权重 ----
  // 五项证据加权求和，权重之和为 1。这些数是经验值（不学习、不训练），
  // 取值理由见 observation.hpp 的 Evidence 注释。
  // 第三项从「空隙是暗的」改成「内部有数字图案」：同上，自发光目标的内部是亮的。
  float conf_w_geometry = 0.25f;
  float conf_w_photometric = 0.25f;
  float conf_w_fill = 0.10f;
  float conf_w_size_margin = 0.10f;
  float conf_w_digit = 0.30f;
};

// ---------------------------------------------------------------------------
// 装甲板
// ---------------------------------------------------------------------------
enum class ArmorSize
{
  Small = 0,   // 小装甲板
  Large = 1,   // 大装甲板
  Unknown = 2, // 间距比例卡在阈值附近，留给人看
};

std::string to_string(ArmorSize s);

struct Armor
{
  LightBar left;
  LightBar right;
  cv::Point2f center;                   // 两灯条中心的中点
  float angle_deg = 0.0f;               // 装甲板朝向：沿「左灯条 → 右灯条」方向，归一到 [-90, 90)
  float spacing = 0.0f;                 // 两灯条中心距离（像素）
  float spacing_ratio = 0.0f;           // spacing / 平均灯条长度
  float mean_length = 0.0f;             // 两灯条平均长度
  ArmorSize size = ArmorSize::Unknown;
  ArmorColor color = ArmorColor::Unknown;   // 由两根灯条共同决定（必须同色才会配对）
  float score = 0.0f;                   // 几何自洽度评分（0～1），用于冲突消解排序
  // 内部图案证据（0～1）。由 detector 在配对之后测，见 interior.hpp。
  // 放在 Armor 里是因为「冲突消解要按综合得分排序」，而综合得分必须有它。
  float digit_score = 0.0f;
  bool digit_ok = true;                 // 内部图案证据是否成立（区域退化时不判死）
  float digit_p95 = 0.0f;               // 内部区域的 95 分位亮度（诊断）
  float digit_area_frac = 0.0f;         // 内部亮块面积占比（诊断）

  // 装甲板四个角点，顺序同 LightBar::corners 的约定：左上、右上、右下、左下。
  // 也就是「左灯条的上端、右灯条的上端、右灯条的下端、左灯条的下端」。
  std::array<cv::Point2f, 4> corners() const;

  // 用这四角点做透视变换，把中间的「数字」区域摆正切出来。
  // 返回空 Mat 表示这块区域退化（面积太小 / 越界），调用者必须判空 ——
  // 读文件失败返回的空 Mat 不是有效的全黑图像，不能当图用。
  cv::Mat extractNumberROI(const cv::Mat & image_bgr, int out_width, int out_height,
    const DetectorParams & p) const;
};

// ---------------------------------------------------------------------------
// 一次检测的全部结果（内部诊断）
// ---------------------------------------------------------------------------
// 一个轮廓的「体检记录」：不管它过没过，都把量到的数和拒因留下。
//
// 为什么要有这个：`--verbose` 以前只能打印**通过筛选**的灯条，于是「灯条=1」这种
// 最常见的失败根本看不出第二个候选去哪了 —— 是被面积挡了？被对比度挡了？还是压根
// 没被切出来？三种情况的修法完全不同。把被拒的候选也打出来，这类问题一眼就能定位。
struct BarTrace
{
  cv::Point2f center;
  float area = 0.0f;
  float length = 0.0f;
  float width = 0.0f;
  float aspect = 0.0f;
  float fill_ratio = 0.0f;
  float tilt_deg = 0.0f;
  float contrast = 0.0f;
  float inside_mean = 0.0f;
  float surround_mean = 0.0f;
  float color_rb = 0.0f;
  int color = 0;    // 0 = unknown，1 = red，2 = blue
  int code = 0;     // 0 = 通过；1 面积 2 长度 3 长宽比 4 凸度 5 倾角 6 对比度 7 颜色
  int pass = 0;     // 由第几档阈值切出来的（0 = 基准档）
};

// 「逐级通过表」的计数器（讲义 5.2）。每一项都对应流程的一级，
// 左边是这一级之后剩下的候选总数，右边是其中真目标的个数（真目标数由离线程序按真值标）。
struct StageCounts
{
  // 前三级只统计「基准档」（单档阈值 + solid 形态学），这样它们之间是真包含关系，
  // 能直接读出「真目标在哪一级被误杀」。后三级是各档并集之后的结果 ——
  // 多档并集会改变前级计数，混在一起列会得到一张对不上的表。
  int contours_base = 0;        // ① 基准档阈值分割后的轮廓
  int bars_base = 0;            // ② 基准档里过了形状+光度+颜色的灯条
  int pairs_base = 0;           // ③ 基准档里同色配对 + 部件独占之后的候选板
  // 后三级：全部档（含 thin 通道）并集去重之后
  int bars_union = 0;
  int pairs_union = 0;
  int after_digit = 0;          // ⑥ 末级（数字证据 + 外框重叠抑制）之后的最终输出
};

struct DetectionResult
{
  std::vector<LightBar> light_bars;     // 通过几何筛选的灯条
  std::vector<Armor> armors;            // 配对成功且过尺寸判定的装甲板
  std::vector<BarTrace> bar_traces;     // 每个候选轮廓的体检记录（--verbose 用）
  StageCounts stages;                   // 逐级通过表
  int raw_contour_count = 0;            // findContours 拿到的原始轮廓数（排错用）
  int bars_rejected_shape = 0;          // 被面积/长度/长宽比/凸度/倾角/对比度筛掉的轮廓总数
  // 上一行按规则拆开。调参时看这几个数就知道该动哪个参数，不用猜。
  int bars_rejected_area = 0;
  int bars_rejected_length = 0;
  int bars_rejected_aspect = 0;
  int bars_rejected_fill = 0;
  int bars_rejected_tilt = 0;
  int bars_rejected_contrast = 0;       // 亮度对比不够（「像噪声」）
  int bars_rejected_color = 0;          // 颜色不可判 / 不在检测范围内（白光、异色）
  int bars_refined = 0;                 // 用半高宽重测过长度的灯条数
  int passes_overflowed = 0;            // 因轮廓数爆炸被整档丢弃的档数
  int pairs_rejected_angle = 0;         // 配对时因角度差被拒
  int pairs_rejected_length = 0;        // 因长度差被拒
  int pairs_rejected_spacing = 0;       // 因间距/对齐被拒
  int pairs_rejected_color = 0;         // 因两灯条颜色不同被拒
  int pairs_suppressed = 0;             // 因与更高分的板共用灯条被抑制
  int armors_rejected_digit = 0;        // 因内部没有数字图案被拒
  int armors_rejected_overlap = 0;      // 因与外框重叠的更高分候选重复被抑制
  int threshold_used = 0;               // 最终采用的阈值（多档时取「第一档」= 基准档）
  int threshold_otsu = 0;               // Otsu 算出来的阈值（自适应模式下才有意义）
  int threshold_percentile = 0;         // 高分位数（诊断用）
  int threshold_gap = 0;                // Gap 策略给出的阈值（诊断用）
  int threshold_method = 0;             // 0=otsu 1=gap 2=percentile 3=fixed
  double foreground_permille = 0.0;     // 亮点像素占比（千分比），判断近景/远景的依据
  // ---- 鲁棒性相关（多档阈值 / 增益）----
  int passes_run = 0;                   // 实际跑了几档阈值
  std::vector<int> thresholds_tried;    // 每一档实际用的阈值（诊断/复现用）
  double gain_applied = 1.0;            // 低照度增益倍率（1.0 = 没放大）
};

}  // namespace itl_armor
