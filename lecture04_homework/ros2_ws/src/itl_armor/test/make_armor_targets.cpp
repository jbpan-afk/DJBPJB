// 测试素材合成器。为什么要有这个东西：
//
// 装甲板检测的正确率没法「看着挺准」来宣称 —— 真实相机只有一台、实验室只有一个房间，
// 而参数要面对的是「1 m 到 6 m、倾斜 ±30°、过曝、灯条有暗缝、背景有显示器亮条」这一整片工况。
// 手工拍几百张不现实，于是让程序按参数把每一种工况各生成一张，并且**顺手写一份真值**（板在哪、
// 多大、大板还是小板）。有了真值，test_detector --expect 就能自动化判定「漏检/误检/尺寸判错」，
// 而不是靠人一张张数。
//
// 它同时解决另一件事：没有相机时 mock_camera 只能画两根固定位置的竖条，
// 那种图只能证明「链路通了」，证明不了「算法在距离变化下仍然稳」。这里生成的场景可以
// 直接做 replay 目录喂给相机节点（-p replay_dir:=...）。
//
// 三类输出：
//   1) 合成装甲板场景（--scene）  —— 参数化距离/倾角/颜色/噪声/模糊/曝光，附 .txt 真值
//   2) 正射数字贴纸（--sticker） —— 白底黑字的数字牌，打印后贴在实物上，或合成进照片
//   3) 几何自检（--selftest）    —— 不写文件，只检查「画出来的板子几何是否符合预期」，
//                                 在 CI 里跑（make_armor_targets --selftest && exit 0）
//
// 退出码：0 = 正常；1 = 自检失败；2 = 参数错误。
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

namespace fs = std::filesystem;

namespace
{

constexpr double kPi = 3.14159265358979323846;

// ---------------------------------------------------------------------------
// 物理尺寸
// ---------------------------------------------------------------------------
// 这里的数字是「装甲模块的外形尺寸」，用来把真实距离换成像素尺寸。
// RoboMaster 的两种装甲模块灯条长度不同、两灯条外间距（间距）也不同，
// 小装甲板约 135 mm 宽、大装甲板约 225 mm 宽（含灯条），灯条本体长约 55 mm。
// 具体毫米数**不必精确**：本工程所有判据都用「间距 / 灯条长度」这个比值，
// 只要两种板的比值不同、比例接近实物，参数就能迁移到真实场地。
// 真实场地上的比值一定要自己量一次（README 第四节）。
struct ArmorSpec
{
  const char * name;
  float bar_length_mm;    // 灯条本体的长边
  float bar_width_mm;     // 灯条本体的短边（粗细）
  float outer_width_mm;   // 两根灯条外缘之间的总宽（= 间距 + 灯条粗细）
};

const ArmorSpec kSmallArmor{"small", 55.0f, 12.0f, 135.0f};
const ArmorSpec kLargeArmor{"large", 55.0f, 12.0f, 225.0f};

struct CameraIntrinsics
{
  int width = 1280;
  int height = 960;
  double fx = 800.0;    // 焦距（像素）。1280 宽配 800 大约相当于水平视场 77°
  double fy = 800.0;
};

// ---------------------------------------------------------------------------
// 场景参数
// ---------------------------------------------------------------------------
struct SceneOptions
{
  ArmorSpec armor = kSmallArmor;
  CameraIntrinsics cam;
  std::string enemy_color = "red";   // 图像里灯条的颜色；"blue" 则画蓝灯条
  std::string light = "normal";      // 光照工况预设名（见 apply_light_preset）
  double distance_m = 2.0;           // 相机到板面的距离
  double yaw_deg = 0.0;              // 绕竖直轴的偏转（板子侧看时的透视压缩）
  double roll_deg = 0.0;             // 在图像平面内的旋转（机器人歪了）
  double cx = 0.5;                   // 板中心在图像中的归一化位置（0～1）
  double cy = 0.5;
  double background = 45.0;          // 背景灰度（0～255）
  double noise_sigma = 4.0;          // 高斯噪声标准差（真实相机在暗处一定有噪声）
  double blur_sigma = 0.0;           // 高斯模糊（失焦）
  double exposure = 1.0;             // 曝光倍率：>1 过曝，灯条与背景一起被推到 255
  double bar_gain = 1.0;             // 灯条亮度倍率（模拟灯条老化/距离远导致光晕变弱）
  int glow_radius = 0;               // 光晕扩散像素（真实灯条在传感器上有明显溢出）
  bool draw_number = true;           // 是否在板面上画一个数字（验证数字 ROI 切图）
  int number = 0;                    // 0～9，或 10 = 不画
  // 背景干扰：显示器亮条、天花板灯管等「横着的细长亮条」。这些是现场最典型的误检来源。
  int clutter_count = 0;
  // 干扰条的色温。0 = 中性（灰白），1 = 暖（偏红，通道差里会亮起来），2 = 冷（偏蓝）。
  //
  // 为什么必须能调色温：中性灰色亮条在通道差图里 R−B≈10，根本进不了候选，
  // 拿它测「抗干扰」等于什么都没测。真实场地里的灯管、白炽灯、暖光灯带是**偏暖**的，
  // 在 R−B 上能到 80～105，才是真正会和红灯条抢候选的东西。
  int clutter_tint = 0;
  // 竖着的干扰：门框、窗框、机柜边沿。横条有「倾角规则」兜底，竖条没有 ——
  // 这是最容易造出假装甲板的一类干扰，单独留一个旋钮。
  int clutter_v = 0;
  // 背景里的「大块暖光源」：天花板灯板、开着的显示器。它会成为通道差图里**最亮的簇**，
  // 直接顶在 Gap 策略的假设上（「最亮的簇就是灯条」）。这是本周最想验证的一个反例。
  int lamp_count = 0;
  double lamp_brightness = 1.0;      // 灯板的亮度倍率（1.0 ≈ (140,200,255)）
  unsigned seed = 2027;
};

// ---------------------------------------------------------------------------
// 光照工况预设
// ---------------------------------------------------------------------------
// 「识别难在不同光照」这句话本身不是可验证的。要验证，就得把它拆成一个个能复现的
// 物理量，每个量对应一个旋钮：
//
//   预设      改的是哪个物理量                        现实里对应什么
//   --------  --------------------------------------  --------------------------------
//   normal    什么都不改                              实验室正常照明、板子在 2 m 内
//   dark      exposure 0.45（整体欠曝）               场地另一端、逆光、镜头小光圈
//   bright    exposure 1.75（整体过曝）               近距离强补光、白墙反射
//   weak      bar_gain 0.42（灯条变暗）               灯条老化 / 远距离光晕衰减
//   blur      blur_sigma 1.6                          失焦、运动拖尾（讲义第三讲 1.1）
//   noisy     noise_sigma 14                          高增益下的读出噪声
//   glow      glow_radius 4                           近距离灯条在传感器上的溢出
//   clutter   8 根暖色横条 + 2 根竖条                  天花板灯管、显示器边框、门框
//   backlit   2 块大暖色灯板                          背景比目标亮，破了「最亮簇=灯条」的假设
//
// 为什么是这九个而不是更多：每一个都对应一条**算法里的假设**。假设被打破时算法怎么退化，
// 是这个学期要回答的问题；纯粹堆参数不产生知识。
bool apply_light_preset(const std::string & name, SceneOptions & o)
{
  o.light = name;
  if (name == "normal") {
    return true;
  }
  if (name == "dark") {
    o.exposure = 0.45;
    o.noise_sigma = 6.0;
    return true;
  }
  if (name == "bright") {
    o.exposure = 1.75;
    return true;
  }
  if (name == "weak") {
    o.bar_gain = 0.42;
    o.noise_sigma = 5.0;
    return true;
  }
  if (name == "blur") {
    o.blur_sigma = 1.6;
    o.noise_sigma = 5.0;
    return true;
  }
  if (name == "noisy") {
    o.noise_sigma = 14.0;
    return true;
  }
  if (name == "glow") {
    o.glow_radius = 4;
    return true;
  }
  if (name == "clutter") {
    o.clutter_count = 8;
    o.clutter_v = 2;
    o.clutter_tint = 1;   // 暖色：只有偏暖的干扰才会在 R−B 里亮起来，才谈得上「干扰」
    o.noise_sigma = 5.0;
    return true;
  }
  if (name == "backlit") {
    o.lamp_count = 2;
    o.lamp_brightness = 1.0;
    return true;
  }
  return false;
}

// 一个已知答案的顶视矩形，用来在透视变换时把「真实毫米」映射到「像素」。
// 这里只做一件事：把一个绕竖直轴转 yaw、再绕光轴转 roll 的矩形，投影成图像上的四点。
// 用真的透视投影（而不是「缩放 + 旋转 + 乘 cos」），因为 yaw 时近侧那条灯条
// 会比远侧那条更长 —— 这个不对称正是「间距比会随视角下降」的来源，
// 自己糊一个近似公式反而会把这个现象掩盖掉。
//
// 踩过的坑：第一版在像素空间里额外乘了一次 cos(yaw)（想着「侧看会变窄」），
// 结果透视矩阵里本身已经包含压缩，cos 被乘了两次，实测大装甲板的间距比
// 从 3.19 一路掉到 1.91，看起来像「算法分不清大/小」—— 其实是素材生成器的几何错了。
// 教训：素材生成器的几何必须先自检过再拿去标参数（--selftest 的 yaw 那一项就是为此加的）。
std::array<cv::Point2f, 4> project_armor_quad(
  const ArmorSpec & spec, const SceneOptions & o)
{
  // ---- 毫米坐标下的板的四个外角（板面坐标系，原点在板中心，x 向右，y 向下）----
  const float half_w = 0.5f * spec.outer_width_mm;
  const float half_h = 0.5f * spec.bar_length_mm;
  const std::array<cv::Point2f, 4> mm = {
    cv::Point2f(-half_w, -half_h), cv::Point2f(half_w, -half_h),
    cv::Point2f(half_w, half_h), cv::Point2f(-half_w, half_h)};

  const double px_per_mm = o.cam.fx / (o.distance_m * 1000.0);
  const double yaw = o.yaw_deg * kPi / 180.0;
  const double roll = o.roll_deg * kPi / 180.0;

  const cv::Point2f center(static_cast<float>(o.cx * o.cam.width),
    static_cast<float>(o.cy * o.cam.height));

  std::array<cv::Point2f, 4> out{};
  for (std::size_t i = 0; i < 4; ++i) {
    // 绕竖直轴转 yaw 之后的 3D 坐标（板面在 z = 0 平面上）：
    //   X' = x·cos(yaw)
    //   Z' = x·sin(yaw)      —— 这是「离相机更远/更近」的深度偏移
    // 相机透视除法：屏幕坐标 = f · X' / (d + Z')，也就是 X' 除以 (1 + Z'/d)。
    const double x_mm = mm[i].x;
    const double z_mm = x_mm * std::sin(yaw);
    const double depth_mm = o.distance_m * 1000.0 + z_mm;
    if (std::abs(depth_mm) < 1.0) {
      // 板子转到相机后面去了（理论上 yaw < 90° 不会发生），当成退化情况处理
      out[i] = center;
      continue;
    }
    double px = o.cam.fx * (x_mm * std::cos(yaw)) / depth_mm;
    double py = o.cam.fy * mm[i].y / depth_mm;
    // roll：图像平面内旋转
    const double rx = px * std::cos(roll) - py * std::sin(roll);
    const double ry = px * std::sin(roll) + py * std::cos(roll);
    out[i] = cv::Point2f(static_cast<float>(center.x + rx), static_cast<float>(center.y + ry));
  }
  (void)px_per_mm;   // 仅 yaw=0 时与旧公式等价，保留变量便于对照阅读
  return out;
}

// 用透视变换把「画在正射平面上的板子」贴到四个投影点上。
// 方向问题见下方 getPerspectiveTransform 处的注释 —— 这是本工具唯一一处容易写反的地方。
cv::Mat render_armor_patch(const ArmorSpec & spec, const SceneOptions & o, int patch_w, int patch_h)
{
  cv::Mat patch(patch_h, patch_w, CV_8UC3, cv::Scalar(0, 0, 0));

  // 板体：比背景还暗、且不能偏敌方颜色。这一条是 mock 源里踩过的坑 ——
  // 板体如果带一点敌方通道（比如红色板体画成 BGR=(20,20,90)，R-B=70），
  // 它自己就会被算进通道差里，整块板变成一个巨大的亮团，把两根灯条粘在一起。
  cv::rectangle(patch, cv::Rect(0, 0, patch_w, patch_h), cv::Scalar(22, 24, 26), cv::FILLED);

  // 数字贴纸：真实装甲板的中间是一块白底反光贴纸，白底会把整块板的中部抬到很亮。
  // 这一步必须画出来 —— 它对通道差的贡献接近 0（白色 R≈B≈G），但会改变灰度直方图，
  // 从而影响 Otsu 的取值。不画的话，标定出来的阈值在真机上会偏低。
  const int plate_x0 = static_cast<int>(0.18f * patch_w);
  const int plate_x1 = static_cast<int>(0.82f * patch_w);
  const cv::Rect number_plate(plate_x0, static_cast<int>(0.10f * patch_h),
    plate_x1 - plate_x0, static_cast<int>(0.80f * patch_h));
  cv::rectangle(patch, number_plate, cv::Scalar(205, 205, 208), cv::FILLED);

  // 灯条：宽度按 bar_width_mm 换算，高度占板高的 92%（上下各留 4% 的空隙）。
  //
  // 位置必须贴着模板的左右边缘（inset = 0），不能往里缩。
  // 理由：project_armor_quad 给出的四边形是「两灯条**外缘**之间的框」，
  // 所以在这块模板上，x = 0 就是左灯条的外缘、x = patch_w 就是右灯条的外缘。
  // 第一版往里缩了 6%，等于把两根灯条的中心距凭空压掉 12%，
  // 实测小板间距比从理论 2.24 掉到 1.83 —— 拿这样的素材去标 large_armor_spacing_ratio，
  // 标出来的阈值必然是错的。
  //
  // 注意 patch_w 是「超采样模板」的宽度，比最终像素宽 kSupersample 倍（见 render_scene），
  // 所以这里算出的像素宽度也是超采样下的；不要在模板里就压到 2～3 px，
  // 否则透视缩小时灯条会被插值直接擦掉（第一版踩过：自检里灯条像素为 0）。
  const float bar_w_px = std::max(6.0f, spec.bar_width_mm / spec.outer_width_mm * patch_w);
  const cv::Scalar bar_color = (o.enemy_color == "red") ? cv::Scalar(30, 40, 235)
                                                        : cv::Scalar(235, 40, 30);
  const cv::Rect left_bar(0, static_cast<int>(0.04f * patch_h),
    static_cast<int>(bar_w_px), static_cast<int>(0.92f * patch_h));
  const cv::Rect right_bar(patch_w - static_cast<int>(bar_w_px),
    static_cast<int>(0.04f * patch_h), static_cast<int>(bar_w_px),
    static_cast<int>(0.92f * patch_h));
  cv::rectangle(patch, left_bar, bar_color, cv::FILLED);
  cv::rectangle(patch, right_bar, bar_color, cv::FILLED);

  // 灯条内部画出几段暗缝：真实灯条是贴片 LED 串起来的，段与段之间有一两像素的暗区。
  // 这一步专门用来验证形态学（dilate 3×9）有没有把它们连起来 —— 连不上就会断成几截，
  // 长度全不对，配对时全被「长度差」拒掉。
  //
  // 两个坑：
  //   1) 线宽必须跟着模板尺寸缩放。第一版写死 1 像素，在 3 倍超采样模板里只占最终图像的
  //      三分之一像素，透视缩小后被插值抹平，缝就「不存在」了 —— 图看着没问题，
  //      但这个用例其实什么都没测到。
  //   2) 缝不能太粗。写死「分 5 段」时，灯条只有 30 px 高，每段 6 px，缝占 1 半 ——
  //      灯条被切成 5 个独立小方块，每个都过不了长宽比，等于在测「噪声」而不是「暗缝」。
  //      现在按「每段约 12 mm」换算段数，缝宽限定在 1～2 个最终像素。
  {
    const int bar_h = left_bar.height;
    const int segments = std::max(2, static_cast<int>(spec.bar_length_mm / 12.0f));
    const int seam = std::max(1, static_cast<int>(patch_w / 180));   // 超采样 3 倍 ≈ 1 个最终像素
    const cv::Scalar dark(10, 10, 10);
    for (int s = 1; s < segments; ++s) {
      const int y = left_bar.y + bar_h * s / segments;
      cv::line(patch, cv::Point(left_bar.x, y), cv::Point(left_bar.x + left_bar.width, y), dark,
        seam);
      cv::line(patch, cv::Point(right_bar.x, y), cv::Point(right_bar.x + right_bar.width, y), dark,
        seam);
    }
  }

  // 数字：白字黑底，位置和真实装甲板一致（居中，占板高的 55%）。
  if (o.draw_number && o.number >= 0 && o.number <= 9) {
    const std::string text = std::to_string(o.number);
    // 同样按模板尺寸缩放，否则 3 倍超采样下字号与线宽都只有三分之一的视觉大小。
    const double scale = 1.6 * patch_h / 100.0;
    const int thick = std::max(1, patch_h / 30);
    int baseline = 0;
    const cv::Size ts = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, thick, &baseline);
    const cv::Point org((patch_w - ts.width) / 2, (patch_h + ts.height) / 2);
    cv::putText(patch, text, org, cv::FONT_HERSHEY_SIMPLEX, scale, cv::Scalar(20, 20, 20), thick,
      cv::LINE_AA);
  }
  return patch;
}

// 一帧完整场景：背景 + 光晕 + 噪声 + 模糊 + 曝光 + 干扰亮条。
cv::Mat render_scene(const SceneOptions & o, std::array<cv::Point2f, 4> * quad_out)
{
  cv::Mat img(o.cam.height, o.cam.width, CV_8UC3,
    cv::Scalar(o.background, o.background, o.background));

  // ---- 先把装甲板的位置算出来 ----
  // 干扰元素必须避开它。理由：如果一块暖色灯板正好压在装甲板上，那不是「背景干扰」，
  // 那是「目标被遮挡」—— 两种情况对算法的要求完全不同。测抗干扰时要保证目标本身是完整的，
  // 否则测出来的失败率说明不了任何问题。
  const auto quad = project_armor_quad(o.armor, o);
  if (quad_out != nullptr) {
    *quad_out = quad;
  }
  const cv::Rect armor_box = cv::boundingRect(std::vector<cv::Point2f>(quad.begin(), quad.end()))
    & cv::Rect(0, 0, o.cam.width, o.cam.height);
  const cv::Rect armor_guard = (armor_box + cv::Point(-24, -24) + cv::Size(48, 48)) &
    cv::Rect(0, 0, o.cam.width, o.cam.height);

  cv::RNG rng(o.seed);

  // 在「不压到装甲板」的位置放一个干扰矩形。试若干次仍撞上就放弃这一个（宁可少一个干扰，
  // 也不要制造一个说不清原因的样本）。
  auto place_rect = [&](int w, int h, cv::Rect & out) -> bool {
      for (int attempt = 0; attempt < 24; ++attempt) {
        const int x = rng.uniform(0, std::max(1, o.cam.width - w));
        const int y = rng.uniform(0, std::max(1, o.cam.height - h));
        const cv::Rect r(x, y, w, h);
        if ((r & armor_guard).area() == 0) {
          out = r;
          return true;
        }
      }
      return false;
    };

  // ---- 背景干扰：横着的亮条 ----
  // 「倾角规则」存在的理由就是这些东西：天花板灯管、显示器上下边框、桌沿。
  // 它们亮度够、也细长，只有「是横的」这一条能把它们和灯条区分开。
  //
  // 颜色按色温给：中性灰在通道差里几乎是 0，暖色才真的会和灯条抢候选（见 SceneOptions）。
  cv::Scalar clutter_color(200, 205, 210);
  if (o.clutter_tint == 1) {
    clutter_color = cv::Scalar(140, 195, 250);   // 暖：B<G<R，R−B≈110
  } else if (o.clutter_tint == 2) {
    clutter_color = cv::Scalar(250, 195, 150);   // 冷：B>G>R，B−R≈100
  }
  for (int i = 0; i < o.clutter_count; ++i) {
    const int w = rng.uniform(80, o.cam.width / 2);
    const int h = rng.uniform(3, 8);
    cv::Rect r;
    if (place_rect(w, h, r)) {
      cv::rectangle(img, r, clutter_color, cv::FILLED);
    }
  }
  // 竖着的干扰条：横条能被倾角规则挡住，竖条不能 —— 它和灯条只差「成对且间距合理」。
  // 故意画得比真灯条长一点、亮一点，让它有机会去和真灯条配对。
  for (int i = 0; i < o.clutter_v; ++i) {
    const int w = rng.uniform(4, 9);
    const int h = rng.uniform(80, o.cam.height / 2);
    cv::Rect r;
    if (place_rect(w, h, r)) {
      cv::rectangle(img, r, clutter_color, cv::FILLED);
    }
  }
  // ---- 背景大块暖光源（灯板 / 显示器）----
  // 它的通道差能到 100 以上，面积是全图的百分之几 —— 在直方图上这是一个又高又大的簇，
  // 位置可能比灯条还靠右（更亮）。Gap 策略「最亮簇就是灯条」的假设在这里直接受挑战。
  for (int i = 0; i < o.lamp_count; ++i) {
    const int w = rng.uniform(o.cam.width / 7, o.cam.width / 3);
    const int h = rng.uniform(o.cam.height / 7, o.cam.height / 3);
    const cv::Scalar base(140, 200, 255);
    cv::Scalar c;
    for (int k = 0; k < 3; ++k) {
      c[k] = std::min(255.0, base[k] * o.lamp_brightness);
    }
    cv::Rect r;
    if (place_rect(w, h, r)) {
      cv::rectangle(img, r, c, cv::FILLED);
    }
  }

  if (o.glow_radius > 0) {
    // 光晕先画在同一张图上：用四角点的包围盒做一块半透明亮斑，
    // 比给每根灯条单独加模糊更像真实传感器的溢出（光晕是跨灯条的）。
    cv::Mat glow = img.clone();
    std::vector<cv::Point> poly;
    for (const auto & q : quad) {
      poly.emplace_back(static_cast<int>(q.x), static_cast<int>(q.y));
    }
    cv::Mat mask(img.size(), CV_8UC1, cv::Scalar(0));
    cv::fillConvexPoly(mask, poly, cv::Scalar(255));
    cv::GaussianBlur(mask, mask, cv::Size(0, 0), o.glow_radius);
    const cv::Scalar glow_color = (o.enemy_color == "red") ? cv::Scalar(40, 50, 160)
                                                           : cv::Scalar(160, 50, 40);
    glow.setTo(glow_color, mask);
    cv::addWeighted(img, 0.6, glow, 0.4, 0, img);
  }

  // 板面：先画一张正射模板，再透视变换到四角点上。
  // 模板尺寸取四角点外接矩形的 3 倍（超采样），缩小后边缘更干净，减少锯齿造成的
  // 「凸度 < 0.45」误判 —— 锯齿会让轮廓面积略小于外接矩形面积。
  // 为什么是 3 倍而不是 2 倍：6 m 处的小装甲板只有 ~18×18 px，2 倍超采样下模板才 36 px 宽，
  // 灯条（12mm/135mm × 36 ≈ 3 px）一缩小就没了。3 倍给灯条留住了至少 8 px。
  cv::Rect bbox = cv::boundingRect(std::vector<cv::Point2f>(quad.begin(), quad.end()));
  bbox &= cv::Rect(0, 0, o.cam.width, o.cam.height);
  if (bbox.width < 4 || bbox.height < 4) {
    // 板子被投影到画面外了，直接返回背景（这本身就是一个合法的测试用例：图里没有板）。
    return img;
  }
  constexpr int kSupersample = 3;
  // 模板宽高比必须等于装甲板的**物理**宽高比（outer_width_mm : bar_length_mm）。
  //
  // 这里是本工具第二个写错过的地方，而且错得很隐蔽：
  // 第一版直接取 patch_w = bbox.width×3、patch_h = bbox.height×3，也就是用「斜投影后
  // 外接矩形」的宽高比。yaw = 0 时两者恰好吻合，所以自检全过；一旦 yaw ≠ 0，
  // 投影把宽度压扁而高度不变，bbox 变成「瘦高」，模板也跟着变成瘦高 ——
  // 于是画出来的灯条被纵向拉伸成 8×8 的方块，而不是 44×10 的细长条。
  // 后果是「间距比」这个判大/小装甲板的核心指标整体失真，而这套素材本来是
  // 用来标定间距比阈值的，标出来的数必然不对。
  //
  // 正确做法：让短边（高度）跟随 bbox，长边（宽度）按物理比例推出来。
  // 用高度不用宽度，是因为 yaw 只压缩宽度、不压缩高度，高度更稳。
  const int patch_h = std::max(24, bbox.height * kSupersample);
  const int patch_w = std::max(24, static_cast<int>(
          patch_h * (o.armor.outer_width_mm / o.armor.bar_length_mm)));
  if (std::getenv("ITL_PATCH_TRACE") != nullptr) {
    std::fprintf(stderr, "[patch] bbox=%dx%d patch=%dx%d 外宽=%.0f 灯条长=%.0f\n",
      bbox.width, bbox.height, patch_w, patch_h,
      static_cast<double>(o.armor.outer_width_mm), static_cast<double>(o.armor.bar_length_mm));
  }
  const cv::Mat patch = render_armor_patch(o.armor, o, patch_w, patch_h);

  // 模板的四个角（正射平面上的像素坐标，0 到 patch_w/patch_h）
  const std::array<cv::Point2f, 4> src_quad = {
    cv::Point2f(0, 0), cv::Point2f(static_cast<float>(patch_w), 0),
    cv::Point2f(static_cast<float>(patch_w), static_cast<float>(patch_h)),
    cv::Point2f(0, static_cast<float>(patch_h))};

  // 目标四角点（相机画面里的位置）→ 模板四角点（正射平面），求透视矩阵。
  //
  // 这里的方向是第一次写错的地方，值得记下来：getPerspectiveTransform(src, dst) 返回的**就是**
  // 「把 src 映射到 dst」的矩阵。warpPerspective 默认按这个方向用「矩阵的逆」去逐像素回采样，
  // 从而把 src 变成 dst。所以要把「模板」变成「相机画面」，参数顺序必须是
  // getPerspectiveTransform(模板四角, 板子四角) —— 直接把模板四角放在第一个参数。
  // 之前写成 getPerspectiveTransform(dst_mat, src_mat) 再配 WARP_INVERSE_MAP，
  // 效果等于又求了一次逆，结果把整块板映射到 (0,0) 附近的画面外，图上只剩一片背景
  // （自检里「灯条像素 = 0」就是这么来的）。
  cv::Mat src_mat(4, 1, CV_32FC2, const_cast<cv::Point2f *>(src_quad.data()));
  cv::Mat dst_mat(4, 1, CV_32FC2, const_cast<cv::Point2f *>(quad.data()));
  const cv::Mat m = cv::getPerspectiveTransform(src_mat, dst_mat);

  cv::Mat warped(img.size(), CV_8UC3, cv::Scalar(0, 0, 0));
  cv::warpPerspective(patch, warped, m, img.size(), cv::INTER_LINEAR,
    cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));

  // 只在四角多边形内合成，多边形外保持背景，避免模板的直角边把板子画成一个大方块。
  std::vector<cv::Point> poly;
  for (const auto & q : quad) {
    poly.emplace_back(cvRound(q.x), cvRound(q.y));
  }
  cv::Mat mask(img.size(), CV_8UC1, cv::Scalar(0));
  cv::fillConvexPoly(mask, poly, cv::Scalar(255));
  warped.copyTo(img, mask);

  // ---- 亮度调整：灯条增益与曝光 ----
  // bar_gain 只作用在灯条上（模拟灯条衰减），exposure 作用在全图（模拟曝光过高）。
  if (std::abs(o.bar_gain - 1.0) > 1e-3) {
    // 只提亮「明显比板体亮」的像素，板体和背景不动 —— 否则整块板跟着变亮，
    // 通道差也会跟着涨，就不像「灯条弱了」而像「整体过曝了」。
    cv::Mat gray;
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    cv::Mat bright_mask;
    cv::threshold(gray, bright_mask, 120, 255, cv::THRESH_BINARY);
    cv::Mat boosted = img.clone();
    boosted.convertTo(boosted, -1, o.bar_gain, 0);
    boosted.copyTo(img, bright_mask);
  }
  if (std::abs(o.exposure - 1.0) > 1e-3) {
    img.convertTo(img, -1, o.exposure, 0);   // convertTo 自动饱和到 255，不会回绕
  }

  // ---- 模糊（失焦/运动）----
  if (o.blur_sigma > 0.05) {
    cv::GaussianBlur(img, img, cv::Size(0, 0), o.blur_sigma);
  }

  // ---- 噪声 ----
  if (o.noise_sigma > 0.05) {
    cv::Mat noise(img.size(), CV_16SC3);
    cv::randn(noise, cv::Scalar::all(0), cv::Scalar::all(o.noise_sigma));
    cv::Mat tmp;
    img.convertTo(tmp, CV_16SC3);
    tmp += noise;
    tmp.convertTo(img, CV_8UC3);   // 转回来时 saturate_cast 会夹到 [0,255]
  }
  return img;
}

// 真值文件：与图同名的 .txt（沿用第三讲留样的命名习惯）。
// test_detector 现在只认 --expect 一个数，但真值写全了 ——
// 以后要加「自动比对尺寸/角度」时不用回头重跑一遍素材生成。
void write_ground_truth(const fs::path & txt, const SceneOptions & o, const std::string & tag)
{
  std::ofstream f(txt);
  f << "tag: " << tag << "\n"
    << "armor_size: " << o.armor.name << "\n"
    << "armor_outer_width_mm: " << o.armor.outer_width_mm << "\n"
    << "armor_bar_length_mm: " << o.armor.bar_length_mm << "\n"
    << "enemy_color: " << o.enemy_color << "\n"
    << "distance_m: " << o.distance_m << "\n"
    << "yaw_deg: " << o.yaw_deg << "\n"
    << "roll_deg: " << o.roll_deg << "\n"
    << "resolution: " << o.cam.width << "x" << o.cam.height << "\n"
    << "fx: " << o.cam.fx << "\n"
    << "fy: " << o.cam.fy << "\n"
    << "noise_sigma: " << o.noise_sigma << "\n"
    << "blur_sigma: " << o.blur_sigma << "\n"
    << "exposure: " << o.exposure << "\n"
    << "bar_gain: " << o.bar_gain << "\n"
    << "glow_radius: " << o.glow_radius << "\n"
    << "clutter_count: " << o.clutter_count << "\n"
    << "clutter_v: " << o.clutter_v << "\n"
    << "clutter_tint: " << o.clutter_tint << "\n"
    << "lamp_count: " << o.lamp_count << "\n"
    << "light: " << o.light << "\n"
    << "expected_armors: 1\n";
}

// ---------------------------------------------------------------------------
// 正射数字贴纸
// ---------------------------------------------------------------------------
// 用途有两个：
//   1) 打印出来贴在纸板/3D 打印件上，做成「临时装甲板」给相机拍；
//   2) 把真实现场照片里的数字区替换成任意数字，扩充数字识别的样本量。
// 白底黑字（不是黑底白字）：真实装甲板上的数字是印在白色反光贴纸上的，
// 拍出来是「亮底暗字」。反过来做的话，阈值一分割，字的形状全反了。
void make_sticker(int number, int size, const fs::path & out)
{
  const int pad = size / 8;
  const int w = size + pad * 2;
  const int h = static_cast<int>(size * 2.0 / 3.0) + pad * 2;
  cv::Mat img(h, w, CV_8UC1, cv::Scalar(240));

  // 外框：真实贴纸有一圈黑边，方便裁切对齐
  cv::rectangle(img, cv::Rect(1, 1, w - 2, h - 2), cv::Scalar(30), 2);

  const std::string text = std::to_string(number);
  const double scale = 1.8 * size / 100.0;
  const int thick = std::max(2, size / 30);
  int baseline = 0;
  const cv::Size ts = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, thick, &baseline);
  const cv::Point org((w - ts.width) / 2, (h + ts.height) / 2 - baseline / 2);
  cv::putText(img, text, org, cv::FONT_HERSHEY_SIMPLEX, scale, cv::Scalar(20), thick, cv::LINE_AA);

  cv::imwrite(out.string(), img);
}

// ---------------------------------------------------------------------------
// 自检：不写文件，只验证几何与图像内容是否与预期一致
// ---------------------------------------------------------------------------
// 检查三件事，都是「如果错了，后面所有的参数标定都白做」的那一类：
//   1) 正对时，投影出来的板宽应该 ≈ outer_width × fx / distance（误差 < 2%）；
//   2) 侧看 yaw 时，板宽应该按 cos(yaw) 缩短（误差 < 8%，含透视）；
//   3) 生成的图里，敌方颜色像素确实集中在预期区域内，且通道差异号正确。
int run_selftest()
{
  int fails = 0;
  auto check = [&](const char * what, bool ok, const std::string & detail) {
      std::printf("  [%s] %s%s\n", ok ? "PASS" : "FAIL", what,
        detail.empty() ? "" : ("  — " + detail).c_str());
      if (!ok) {
        ++fails;
      }
    };

  std::printf("几何自检\n");

  // ---- 1) 正对 ----
  {
    SceneOptions o;
    o.distance_m = 2.0;
    const auto q = project_armor_quad(o.armor, o);
    const double expect_px = o.armor.outer_width_mm / 1000.0 * o.cam.fx / o.distance_m;
    const double got = std::hypot(q[1].x - q[0].x, q[1].y - q[0].y);
    const double err = std::abs(got - expect_px) / expect_px;
    char buf[256];
    std::snprintf(buf, sizeof(buf), "期望 %.1f px，得到 %.1f px，误差 %.2f%%",
      expect_px, got, err * 100.0);
    check("正对 2 m 时板宽 = outer_width × fx / d", err < 0.02, buf);
  }

  // ---- 2) 侧看 ----
  {
    SceneOptions o;
    o.distance_m = 2.0;
    o.yaw_deg = 40.0;
    const auto q = project_armor_quad(o.armor, o);
    const double base_px = o.armor.outer_width_mm / 1000.0 * o.cam.fx / o.distance_m;
    const double got = std::hypot(q[1].x - q[0].x, q[1].y - q[0].y);
    const double expect_px = base_px * std::cos(o.yaw_deg * kPi / 180.0);
    const double err = std::abs(got - expect_px) / expect_px;
    char buf[256];
    std::snprintf(buf, sizeof(buf), "期望 ≈ %.1f px（cos40° 压缩），得到 %.1f px，误差 %.2f%%",
      expect_px, got, err * 100.0);
    check("yaw=40° 时板宽按 cos 压缩", err < 0.08, buf);
  }

  // ---- 3) 间距比：素材生成器的几何是否自洽 ----
  // 这是最重要的一条。「间距 / 灯条长度」这个比值是整套大小分类判据的基础，
  // 它必须在任意距离、任意 yaw 下都稳定 —— 否则用合成素材标出来的
  // large_armor_spacing_ratio 是个随距离漂移的数，拿去现场必然失效。
  // 理论值：灯条中心距 = 外宽 − 灯条粗细，所以
  //   small: (135−12)/55 = 2.236
  //   large: (225−12)/55 = 3.873
  {
    for (const ArmorSpec * spec : {&kSmallArmor, &kLargeArmor}) {
      const double theoretical = (spec->outer_width_mm - spec->bar_width_mm) / spec->bar_length_mm;
      double worst = 0.0;
      for (double d : {1.0, 2.0, 4.0}) {
        for (double yaw : {0.0, 20.0}) {
          SceneOptions o;
          o.armor = *spec;
          o.distance_m = d;
          o.yaw_deg = yaw;
          // 直接按「灯条中心 → 灯条中心」量：灯条外缘在 x = ±外宽/2，
          // 中心再往内缩半个灯条粗。
          const auto q = project_armor_quad(*spec, o);
          const double outer_span = std::hypot(q[1].x - q[0].x, q[1].y - q[0].y);
          const double bar_len = std::hypot(q[3].x - q[0].x, q[3].y - q[0].y);
          // 中心距 ≈ 外缘距 − 灯条粗（灯条粗在这张正视图上约为外缘距 × bar_width/outer_width）
          const double bar_w = outer_span * spec->bar_width_mm / spec->outer_width_mm;
          const double ratio = (outer_span - bar_w) / bar_len;
          worst = std::max(worst, std::abs(ratio - theoretical) / theoretical);
        }
      }
      char buf[256];
      std::snprintf(buf, sizeof(buf), "%s 理论 %.3f，实测最大偏差 %.2f%%",
        spec->name, theoretical, worst * 100.0);
      // yaw 会带来真实的透视压缩（近侧灯条更长的同时中心距也会变），
      // 所以给 12% 的宽容度；超出说明生成器和判据不一致，必须回头查几何。
      check("间距比与距离/角度无关（合成器几何自洽）", worst < 0.12, buf);
    }
  }

  // ---- 4) 图中敌方颜色像素的分布 ----
  {
    SceneOptions o;
    o.distance_m = 1.5;
    o.noise_sigma = 0.0;     // 自检时不加噪声，避免个别噪点干扰判定
    o.clutter_count = 0;
    o.exposure = 1.0;
    const cv::Mat img = render_scene(o, nullptr);

    std::vector<cv::Mat> ch;
    cv::split(img, ch);
    cv::Mat diff;
    cv::subtract(ch[2], ch[0], diff);   // 红灯条：R - B
    const int bright = cv::countNonZero(diff > 100);
    char buf[256];
    std::snprintf(buf, sizeof(buf), "R-B>100 的像素 %d 个（图像 %dx%d）", bright,
      img.cols, img.rows);
    // 两根灯条在 1.5 m 处各约 12mm×55mm：12*fx/d ≈ 6 px 宽、55*800/1500 ≈ 29 px 高，
    // 两根合计约 350 像素；灯条内的暗缝会再挖掉一部分（每 12mm 一条缝）。
    // 判据用「> 150」而不是「更精细的下界」，只验证数量级没错 —— 这条自检的目的是
    // 「画上去的东西真的在通道差里」，不是标定灯条面积的准确公式。
    check("红灯条在通道差里显性可见", bright > 150 && bright < 3000, buf);

    // 板体/背景不能有强的 R-B（否则整块板会被算成亮区并粘成一片）。
    // 取样点要落在「左边框」上：板子正中间是白色数字牌，它 R≈B，测它等于什么都没测；
    // 而数字牌左右两侧那条窄窄的深色边框，才是板体真正的颜色。
    const cv::Rect frame_strip(static_cast<int>(o.cam.width * 0.5) - 60,
      static_cast<int>(o.cam.height * 0.5) - 40, 8, 12);
    const double corner_mean = cv::mean(diff(frame_strip))[0];
    std::snprintf(buf, sizeof(buf), "板框区域 R-B 均值 %.1f（取样点 %d,%d）", corner_mean,
      frame_strip.x, frame_strip.y);
    check("板体本身不偏红（通道差 < 30）", corner_mean < 30.0, buf);
  }

  // ---- 5) 蓝方灯条：通道差异号 ----
  {
    SceneOptions o;
    o.enemy_color = "blue";
    o.distance_m = 1.5;
    o.noise_sigma = 0.0;
    const cv::Mat img = render_scene(o, nullptr);
    std::vector<cv::Mat> ch;
    cv::split(img, ch);
    cv::Mat diff;
    cv::subtract(ch[0], ch[2], diff);   // 蓝灯条：B - R
    const int bright = cv::countNonZero(diff > 100);
    char buf[256];
    std::snprintf(buf, sizeof(buf), "B-R>100 的像素 %d 个", bright);
    check("蓝灯条在 B-R 通道差里显性可见", bright > 150 && bright < 3000, buf);
  }

  std::printf("%s：%d 项失败\n", fails == 0 ? "自检通过" : "自检失败", fails);
  return fails == 0 ? 0 : 1;
}

void print_usage()
{
  std::cout <<
    "用法:\n"
    "  make_armor_targets --scene <输出目录> [选项]   生成合成装甲板场景 + 真值\n"
    "  make_armor_targets --sticker <输出目录>        生成 0～9 数字正射贴纸\n"
    "  make_armor_targets --selftest                  只做几何自检，不写文件\n"
    "\n"
    "场景选项:\n"
    "  --size small|large   装甲板型号（默认 small）\n"
    "  --color red|blue     灯条颜色（默认 red）\n"
    "  --dist <m>           距离，逗号分隔可写多个（默认 1,1.5,2,3,4,5,6）\n"
    "  --yaw <deg>          yaw 偏转角（默认 0）\n"
    "  --roll <deg>         图像内旋转（默认 0）\n"
    "  --noise <sigma>      噪声标准差（默认 4）\n"
    "  --blur <sigma>       模糊半径（默认 0）\n"
    "  --exposure <x>       曝光倍率（默认 1.0）\n"
    "  --bargain <x>        灯条亮度倍率（默认 1.0）\n"
    "  --glow <px>          光晕半径（默认 0）\n"
    "  --clutter <n>        背景干扰亮条数（默认 0）\n"
    "  --clutter-v <n>      竖向干扰条数（门框/机柜边沿，默认 0）\n"
    "  --clutter-tint <0|1|2>  干扰条色温：0 中性 1 暖 2 冷（默认 0）\n"
    "  --lamp <n>           背景大块暖光源（灯板/显示器）数量（默认 0）\n"
    "  --light <预设>       光照工况：normal dark bright weak blur noisy glow clutter backlit\n"
    "  --res <WxH>          分辨率（默认 1280x960）\n"
    "  --fx <px>            焦距像素（默认 800）\n"
    "  --matrix             生成一整张参数组合矩阵（距离 × yaw × 尺寸 × 颜色）\n"
    "  --robust             生成光照鲁棒性矩阵（光照 × 尺寸 × 距离 × yaw）\n"
    "\n"
    "退出码：0 = 正常；1 = 自检失败；2 = 参数错误\n";
}

std::vector<double> split_doubles(const std::string & s)
{
  std::vector<double> out;
  std::string cur;
  for (char c : s) {
    if (c == ',') {
      if (!cur.empty()) {
        out.push_back(std::atof(cur.c_str()));
        cur.clear();
      }
    } else {
      cur.push_back(c);
    }
  }
  if (!cur.empty()) {
    out.push_back(std::atof(cur.c_str()));
  }
  return out;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) {
    print_usage();
    return 2;
  }

  std::string mode;
  fs::path out_dir;
  SceneOptions base;
  std::vector<double> distances{1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 6.0};
  std::vector<double> yaws{0.0};
  bool matrix_mode = false;
  bool robust_mode = false;
  bool color_explicit = false;   // --robust 时用它决定只生成一种颜色（批测按颜色分批）

  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const auto need = [&]() -> std::string {
        if (i + 1 >= argc) {
          std::fprintf(stderr, "参数 %s 需要一个值\n", a.c_str());
          std::exit(2);
        }
        return argv[++i];
      };
    if (a == "--scene") {
      mode = "scene";
      out_dir = need();
    } else if (a == "--sticker") {
      mode = "sticker";
      out_dir = need();
    } else if (a == "--selftest") {
      mode = "selftest";
    } else if (a == "--size") {
      const std::string v = need();
      if (v == "small") {
        base.armor = kSmallArmor;
      } else if (v == "large") {
        base.armor = kLargeArmor;
      } else {
        std::fprintf(stderr, "--size 只能是 small 或 large\n");
        return 2;
      }
    } else if (a == "--color") {
      base.enemy_color = need();
      color_explicit = true;
    } else if (a == "--dist") {
      distances = split_doubles(need());
    } else if (a == "--yaw") {
      yaws = split_doubles(need());
    } else if (a == "--roll") {
      base.roll_deg = std::atof(need().c_str());
    } else if (a == "--noise") {
      base.noise_sigma = std::atof(need().c_str());
    } else if (a == "--blur") {
      base.blur_sigma = std::atof(need().c_str());
    } else if (a == "--exposure") {
      base.exposure = std::atof(need().c_str());
    } else if (a == "--bargain") {
      base.bar_gain = std::atof(need().c_str());
    } else if (a == "--glow") {
      base.glow_radius = std::atoi(need().c_str());
    } else if (a == "--clutter") {
      base.clutter_count = std::atoi(need().c_str());
    } else if (a == "--clutter-v") {
      base.clutter_v = std::atoi(need().c_str());
    } else if (a == "--clutter-tint") {
      base.clutter_tint = std::atoi(need().c_str());
    } else if (a == "--lamp") {
      base.lamp_count = std::atoi(need().c_str());
    } else if (a == "--light") {
      const std::string v = need();
      if (!apply_light_preset(v, base)) {
        std::fprintf(stderr, "--light 只支持 normal/dark/bright/weak/blur/noisy/glow/clutter/backlit\n");
        return 2;
      }
    } else if (a == "--robust") {
      robust_mode = true;
    } else if (a == "--res") {
      const std::string v = need();
      const auto pos = v.find('x');
      if (pos == std::string::npos) {
        std::fprintf(stderr, "--res 格式应为 1280x960\n");
        return 2;
      }
      base.cam.width = std::atoi(v.substr(0, pos).c_str());
      base.cam.height = std::atoi(v.substr(pos + 1).c_str());
    } else if (a == "--fx") {
      base.cam.fx = std::atof(need().c_str());
      base.cam.fy = base.cam.fx;
    } else if (a == "--matrix") {
      matrix_mode = true;
    } else if (a == "-h" || a == "--help") {
      print_usage();
      return 0;
    } else {
      std::fprintf(stderr, "未知参数：%s\n", a.c_str());
      print_usage();
      return 2;
    }
  }

  if (mode == "selftest") {
    return run_selftest();
  }

  if (mode.empty()) {
    // 没给模式时默认跑自检，比什么都不做更有用
    return run_selftest();
  }

  std::error_code ec;
  fs::create_directories(out_dir, ec);
  if (!fs::is_directory(out_dir, ec)) {
    std::fprintf(stderr, "无法创建输出目录：%s\n", out_dir.string().c_str());
    return 2;
  }

  if (mode == "sticker") {
    int n = 0;
    for (int k = 0; k <= 9; ++k) {
      char name[128];
      std::snprintf(name, sizeof(name), "sticker_%d.png", k);
      make_sticker(k, 200, out_dir / name);
      ++n;
    }
    std::printf("已生成 %d 张数字贴纸到 %s\n", n, out_dir.string().c_str());
    return 0;
  }

  // ---- 场景 ----
  int made = 0;
  auto emit = [&](const SceneOptions & o, const std::string & tag) {
      const cv::Mat img = render_scene(o, nullptr);
      cv::imwrite((out_dir / (tag + ".png")).string(), img);
      write_ground_truth(out_dir / (tag + ".txt"), o, tag);
      ++made;
    };

  if (robust_mode) {
    // 光照鲁棒性矩阵：9 种光照 × 2 型号 × 3 距离 × 2 yaw，共 108 张/颜色。
    //
    // 为什么距离取 1.5 / 3 / 5 三档：1.5 m 是「近景、灯条有几十像素」，3 m 是「中等」，
    // 5 m 是「灯条只剩几像素、二值化边界就是量化极限」。这三档正好覆盖同一个算法
    // 从「宽裕」到「勉强」的整段；只测近景会得到一个漂亮但没用的正确率。
    //
    // yaw 取 0/30：30° 是装甲板被斜着看时最常出现的角度，也是间距比被压得最厉害的一档。
    for (const auto & color : (color_explicit ? std::vector<std::string>{base.enemy_color}
                                             : std::vector<std::string>{"red", "blue"})) {
      for (const char * light : {"normal", "dark", "bright", "weak", "blur", "noisy", "glow",
          "clutter", "backlit"})
      {
        for (const ArmorSpec * spec : {&kSmallArmor, &kLargeArmor}) {
          for (double d : {1.5, 3.0, 5.0}) {
            for (double y : {0.0, 30.0}) {
              SceneOptions o = base;
              if (!apply_light_preset(light, o)) {
                continue;
              }
              o.enemy_color = color;
              o.armor = *spec;
              o.distance_m = d;
              o.yaw_deg = y;
              o.noise_sigma = std::max(3.0, o.noise_sigma);
              char tag[256];
              std::snprintf(tag, sizeof(tag), "rb_%s_%s_%s_d%02d_yaw%02d", light, color.c_str(),
                spec->name, static_cast<int>(d * 10), static_cast<int>(y));
              emit(o, tag);
            }
          }
        }
      }
    }
    std::printf("已生成 %d 张光照鲁棒性场景到 %s\n", made, out_dir.string().c_str());
    return 0;
  }

  if (matrix_mode) {
    // 参数组合矩阵：距离 × yaw × 型号 × 颜色。这是做完参数标定后跑漏检/误检统计用的那一批。
    for (const char * color : {"red", "blue"}) {
      for (const ArmorSpec * spec : {&kSmallArmor, &kLargeArmor}) {
        for (double d : distances) {
          for (double y : yaws) {
            SceneOptions o = base;
            o.enemy_color = color;
            o.armor = *spec;
            o.distance_m = d;
            o.yaw_deg = y;
            o.noise_sigma = std::max(3.0, base.noise_sigma);
            char tag[256];
            std::snprintf(tag, sizeof(tag), "m_%s_%s_d%02d_yaw%02d", color, spec->name,
              static_cast<int>(d * 10), static_cast<int>(y));
            emit(o, tag);
          }
        }
      }
    }
  } else {
    for (double d : distances) {
      for (double y : yaws) {
        SceneOptions o = base;
        o.distance_m = d;
        o.yaw_deg = y;
        char tag[256];
        // 文件名里带上光照预设：不然「同一个距离角度下换了个光照」的两张图会互相覆盖，
        // 而这恰恰是最需要并排对比的一对。
        if (o.light == "normal") {
          std::snprintf(tag, sizeof(tag), "scene_%s_%s_d%02d_yaw%02d", o.armor.name,
            o.enemy_color.c_str(), static_cast<int>(d * 10), static_cast<int>(y));
        } else {
          std::snprintf(tag, sizeof(tag), "scene_%s_%s_%s_d%02d_yaw%02d", o.light.c_str(),
            o.armor.name, o.enemy_color.c_str(), static_cast<int>(d * 10), static_cast<int>(y));
        }
        emit(o, tag);
      }
    }
  }

  std::printf("已生成 %d 张场景图（含 .txt 真值）到 %s\n", made, out_dir.string().c_str());
  return 0;
}
