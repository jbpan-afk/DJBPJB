// 一次检测里所有数据结构的定义。只依赖 OpenCV 的 core / imgproc，不依赖 ROS ——
// 这样同一套算法既能编进 ROS 2 节点，也能被 test_detector 这个纯命令行程序直接调用，
// 调参时不用起 ros2、不用接相机（第二讲「算法和通信分开」）。
#pragma once

#include <array>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

namespace itl_armor
{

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
  // 光度：灯条内部的通道差均值，和它「周围一圈」的均值。
  // 这两项是置信度模型里唯一直接来自灰度（而不是来自掩膜形状）的证据，
  // 也是「小目标 vs 噪声」的真正判据 —— 掩膜上看不出两者的区别（讲义 3.3）。
  float inside_mean = 0.0f;
  float surround_mean = 0.0f;
  float contrast = 0.0f;    // inside_mean - surround_mean，> 0 才像灯条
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
// 还是「找到了但配对失败」（讲义 3.3 的分层排错）。
struct DebugImages
{
  bool enabled = false;
  int max_saved = 3;                    // 一次运行最多存几帧（30 fps 下存满就是几十 MB）
  int saved = 0;
  cv::Mat gray_diff;                    // 通道差灰度
  cv::Mat binary;                       // 二值掩膜
  cv::Mat light_bars;                   // 画上灯条与配对结果的图（由调用方决定画在哪张底图上）
};

// ---------------------------------------------------------------------------
// 检测参数
// ---------------------------------------------------------------------------
// 全部集中在结构体里，由调用方（ROS 参数或命令行）一次性填好传进去。
// 好处是检测函数本身不读全局变量，也不读参数服务器，测试时可以直接换一套参数。
struct DetectorParams
{
  // ---- 1. 颜色：通道差 ----
  // 讲义 2.2：饱和减法 R-B 筛偏红、B-R 筛偏蓝，负值截断为 0，不会下溢回绕。
  // 大疆的灯条是红蓝两色，所以「我方灯条」会在通道差里变成高亮，另一方的灯条变 0。
  std::string enemy_color = "red";      // red / blue

  // ---- 2. 分割 ----
  // 0 = 用自适应阈值（近景用 Otsu×rel_threshold，远景用高分位数，见 brightness.hpp）；
  // >0 = 固定阈值。固定阈值在光照变化时会整片失效（讲义 3.3 的 75/130 反例），
  // 只有在曝光被锁死、环境可控时才建议填固定值。
  int binary_threshold = 0;
  // 自适应模式下允许使用的方法。两个都设 false 就是只用 Otsu ——
  // 保留开关是为了能复现「远景 Otsu 失效」那个问题，README 第五节有对比记录。
  bool auto_use_gap = true;
  bool auto_use_percentile = false;     // 分位数实测会被噪声淹掉，默认只作对照
  int min_brightness = 60;              // 自适应阈值的绝对下限（太暗的像素不可能是灯条）
  int max_brightness = 220;             // 自适应阈值的绝对上限（防止整幅图都亮时阈值跟着涨到 255）
  double rel_threshold = 0.35;          // Otsu 策略：阈值 = Otsu × 这个系数
  double percentile = 99.9;             // 分位数策略：取通道差图的第几百分位
  int gap_width = 6;                    // Gap 策略：连续多少个灰度没有像素算「空档」
  double cluster_top_frac = 0.01;       // Gap 策略：从顶端往下累计到这个比例的像素算簇顶（挡孤立噪点）
  double cluster_top_min_px = 12.0;     // Gap 策略：簇顶判据的绝对像素下限，与上面的比例取较大者

  // 形态学核：横向窄、纵向长（竖直矩形），只管竖直方向的断点，不横向粘连两根灯条。
  // 用正方形核（例如 3×3）会把两根灯条之间的间隔一起填上，整块板变成一个团，
  // 这一条是实测踩出来的，详见 README 第五节。
  int morph_kernel_h = 3;               // 横向核宽（奇数）
  int morph_kernel_v = 9;               // 纵向核高（奇数）
  bool dilate = true;                   // 先膨胀再闭运算：光晕弱时轮廓会碎，先连上再闭

  // ---- 3. 灯条筛选 ----
  // 面积/长度下限比第四讲第一版低了很多（20→8、8→5）。原因见 light_bar.hpp 的 min_contrast：
  // 「是不是灯条」不该用面积判断，而该用「它比周围亮多少」判断。
  // 用面积当地板，等于把「远距离」这一整段工况删掉 —— 5 m 外的灯条在掩膜里只有 7 个像素。
  float min_area = 8.0f;                // 轮廓面积下限（像素）
  float max_area_ratio = 0.05f;         // 面积上限 = 全图面积 × 这个值，滤掉整片反光
  float min_length = 5.0f;              // 灯条长度下限（像素）
  float min_aspect = 1.5f;              // 长宽比下限（长边 / 短边）
  // 长宽比上限要放到 20 左右：典型的比赛灯条约 20:1 ～ 40:1（细长），
  // 放到 12 会把绝大多数真灯条拦在门外。反过来「横着的亮条」由倾角规则挡，
  // 「四四方方的反光」由长宽比下限挡，所以上限不需要压得太紧。
  float max_aspect = 20.0f;             // 长宽比上限
  float min_fill_ratio = 0.45f;         // 凸度：轮廓面积 / 外接旋转矩形面积
  float max_tilt_deg = 35.0f;           // 与竖直方向的最大夹角（超过说明不是竖着的灯条）
  float min_contrast = 20.0f;           // 灯条内部 − 周围 的通道差均值下限（光度校验）
  int max_contours_per_pass = 400;      // 单档轮廓数上限，超过整档丢弃（溢出保护）
  bool refine_extent = true;            // 用灰度半高点重测灯条长度（消除阈值带来的测量偏差）

  // ---- 4. 灯条配对 ----
  float max_angle_diff = 12.0f;         // 两根灯条的角度差上限（度）
  float max_length_diff_ratio = 0.30f;  // 长度差 / 较长者 的上限（相对容差）
  float length_diff_abs_px = 3.0f;      // 长度差的绝对容差（像素），与相对容差任一满足即可
  float min_spacing_ratio = 0.8f;       // 间距 / 平均灯条长度 的下限
  // 上限从 6.0 放宽到 7.5。为什么：失焦（blur σ=1.6）时灯条两端被削得比中段多，
  // 长度掉一半而间距几乎不变，比值会从 3.9 涨到 6.5 —— 卡在 6.0 上就是「明明看见两根灯条、
  // 却配不成一块板」。7.5 仍然能把「隔着一块板去配」挡住（相邻板 A-C 的比值 > 8）。
  float max_spacing_ratio = 7.5f;       // 间距 / 平均灯条长度 的上限
  float max_y_diff_ratio = 0.35f;       // 两端垂直错位 / 平均灯条长度 的上限
  float min_center_distance = 10.0f;    // 两灯条中心距离下限（像素）

  // ---- 5. 大/小装甲板 ----
  // 判据是「间距 / 平均灯条长度」，两种板的外宽不同、灯条长度相同，比值天然分开。
  // 实测这个比值与距离无关（r = 0.112），只随 yaw 轻微下降，所以一个固定分界值就够了。
  // 完整实测表与「为什么删掉了距离补偿表」见 armor.hpp 的 PairParams。
  // 分界值随「长度的测量方式」变，这一点必须说清楚：第四讲第一版用掩膜长度，
  // 掩膜被膨胀撑长、被阈值削短，比值整体偏低，实测 small 1.65～2.29 / large 2.85～3.96，
  // 所以分界取 2.58。改成半高宽测长之后，长度更接近真实外沿（略短），比值整体上移
  // 约 8%，实测（216 张光照矩阵 + 84 张几何矩阵）small 2.04～2.78 / large 3.50～4.95，
  // 空档中点 3.14。**换测量方式必须重新标定这个数**，它不是物理常数。
  float large_armor_spacing_ratio = 3.14f;

  // ---- 6. 数字区域（只在有分类结果之后才切） ----
  float number_roi_shrink_y = 0.10f;    // 上下各收进 10%，避开两端的卡扣
  float number_roi_shrink_x = 0.08f;    // 左右各收进 8%，避开灯条边缘的光晕

  // ---- 7. 多档阈值（阈值阶梯）----
  // 一帧只用一档阈值，等于把整帧的成败押在「这一帧的自动阈值恰好合适」上。
  // 实测：失焦样本里有 14/24 张是「只切出一根灯条」，而把阈值降 15% 再切一次就有了。
  // 做法是把多档阈值的候选**并集**起来再配对（不是选一档），见 detector.cpp。
  //
  // 为什么是并集而不是「选最好的一档」：选一档需要判断「哪一档更好」，而判断依据
  // （检出数量）在过分割时反而偏向坏结果；并集不需要裁判，坏候选会被后面的几何/光度
  // 规则挡掉，好候选只是「多了一次被看见的机会」。
  bool multi_pass = true;
  int ladder_pass_count = 2;            // 常驻档数（1 = 退回单档）
  double ladder_step = 0.85;            // 每档阈值乘这个系数（<1 = 更宽松）
  int ladder_rescue_passes = 2;         // 前面都没检出时，再补几档更宽松的
  double ladder_rescue_step = 0.72;     // 补档的系数
  // 为什么是 2 档而不是 1 档（实测）：rb_blur_red_large_d50_yaw00（5 m 大板 + 失焦）里
  // 右灯条只剩 7 个像素，基准 91 的 Gap 阈值下面积不够被挡；补一档 0.72×91=66 时它的
  // 面积仍然 < min_area=8；再降一档 0.52×91=47 才长出来。
  // 这一档只在「一块板都没检出」时才跑，所以正常帧完全不受影响（见 05 号日志的耗时分布）。

  // ---- 7.1) 曾经加过、后来删掉的「向上补一档」 ----
  // 有一类失败是这样的：强光 + 失焦时通道差图糊成一片，Gap 给出的分割点掉到
  // min_brightness 以下被夹住，阈值被钉死在地板 60 上，二值化后整块板连成一团
  // （实测 rb_blur_red_large_d15_yaw30：轮廓 1482 个、灯条 18 根、装甲板 0 块），
  // 而固定阈值 70～160 全都能稳定检出。据此加过一档「阈值被夹住就往上抬 1.35 倍」。
  //
  // 加上之后这张图确实救回来了，但**消融实验显示它的独立贡献是 0**（216 张矩阵，
  // 关掉它检出数一模一样）。真正治病的是「每档各自配对」那条改动（见 detector.cpp）：
  // 这张图本来就能在另一档切出好灯条，只是因为坏档的 18 根杂散灯条插进了配对序列、
  // 破坏了「只对相邻灯条配对」的前提，才一块板都配不出来。
  // 病根找到之后，往上补一档就成了纯粹的多余计算，于是删掉。
  // 留在这里是为了记住这条教训：**症状对得上，不等于原因找对了**。
  // 一个改动「看起来有用」和「确实有用」之间，差一次消融实验。

  // ---- 8. 低照度增益 ----
  // 通道差图整体偏暗（灯条老化、远处、小光圈）时，先按比例放大再统计直方图，
  // 让 min_brightness / max_brightness 这两个**绝对**门槛不要咬在信号上。
  //
  // 判据用 Gap 给出的分割点，而不是「高分位数」。这一条是实测改过来的：
  // 99.9 分位在「小目标」场景里由噪声主导（灯条只占全图 0.02%），实测正常光照下
  // 它也只有 18～26 —— 拿它当「信号强度」，会让每一帧都触发增益，把噪声一起放大。
  // Gap 的分割点则真的落在「灯条簇与噪声之间」，才能代表信号强弱。
  bool auto_gain = true;
  int gain_trigger_gap = 90;            // Gap 分割点低于它就认为信号偏弱
  int gain_target_gap = 150;            // 放大到 Gap 分割点 ≈ 这个值
  double gain_max = 2.0;                // 增益上限（再大就是放大噪声，而不是救信号）

  // ---- 9. 颜色判定（逐观测实测，而不是抄参数）----
  // 颜色类别是输出结构体里下游要用的字段，必须来自这一帧的像素，而不是来自启动参数。
  // 做法：在两根灯条的掩膜内部取 BGR 均值，看 R−B 的符号与幅度。
  //
  // 注意它**不参与**「要不要这块板」的决策：分割那一步已经用 enemy_color 选定了通道差方向
  // （红方用 R−B、蓝方用 B−R），反色的灯条在通道差里就是 0，根本进不了候选。
  // 颜色实测的用途是「报告」，不是「筛选」—— 把两件事混在一起，会让失败原因变得不可解释。
  float color_margin = 30.0f;           // |R−B| 至少这么大才敢给出 red/blue，否则 Unknown

  // ---- 10. 置信度权重 ----
  // 五项证据加权求和，权重之和为 1。这些数是经验值（不下学习、不训练），
  // 取值理由写在 observation.hpp 的 Evidence 注释里；实测分布见 README。
  float conf_w_geometry = 0.30f;        // 几何自洽（角度/长度/间距/错位）
  float conf_w_photometric = 0.30f;     // 光度对比（灯条比周围亮多少）
  float conf_w_fill = 0.15f;            // 凸度（像不像实心长条）
  float conf_w_size_margin = 0.10f;     // 尺寸判定离边界多远（越远越可信）
  float conf_w_gap = 0.15f;             // 两灯条之间的「空隙」确实是暗的（不是一整块亮斑）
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
  float score = 0.0f;                   // 几何自洽度评分（0～1，越大越像装甲板），用于多目标时排序

  // 装甲板四个角点，顺序同 LightBar::corners 的约定：左上、右上、右下、左下。
  // 也就是「左灯条的上端、右灯条的上端、右灯条的下端、左灯条的下端」。
  std::array<cv::Point2f, 4> corners() const;

  // 用这四角点做透视变换，把中间的「数字」区域摆正切出来。
  // 返回空 Mat 表示这块区域退化（面积太小 / 越界），调用者必须判空 ——
  // 讲义 2.1：读文件失败返回的空 Mat 不是有效的全黑图像，不能当图用。
  cv::Mat extractNumberROI(const cv::Mat & image_bgr, int out_width, int out_height,
    const DetectorParams & p) const;
};

// ---------------------------------------------------------------------------
// 一次检测的全部结果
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
  int code = 0;     // 0 = 通过；1 面积 2 长度 3 长宽比 4 凸度 5 倾角 6 对比度
  int pass = 0;     // 由第几档阈值切出来的（0 = 基准档）
};

struct DetectionResult
{
  std::vector<LightBar> light_bars;     // 通过几何筛选的灯条
  std::vector<Armor> armors;            // 配对成功且过尺寸判定的装甲板
  std::vector<BarTrace> bar_traces;     // 每个候选轮廓的体检记录（--verbose 用）
  int raw_contour_count = 0;            // findContours 拿到的原始轮廓数（排错用）
  int bars_rejected_shape = 0;          // 被面积/长度/长宽比/凸度/倾角/对比度筛掉的轮廓总数
  // 上一行按规则拆开。调参时看这几个数就知道该动哪个参数，不用猜。
  int bars_rejected_area = 0;
  int bars_rejected_length = 0;
  int bars_rejected_aspect = 0;
  int bars_rejected_fill = 0;
  int bars_rejected_tilt = 0;
  int bars_rejected_contrast = 0;       // 灰度对比度不够（「像噪声」）
  int bars_refined = 0;                 // 用半高宽重测过长度的灯条数
  int passes_overflowed = 0;            // 因轮廓数爆炸被整档丢弃的档数
  int pairs_rejected_angle = 0;         // 配对时因角度差被拒
  int pairs_rejected_length = 0;        // 因长度差被拒
  int pairs_rejected_spacing = 0;       // 因间距/对齐被拒
  int pairs_suppressed = 0;             // 因与更高分的板共用灯条被抑制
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
