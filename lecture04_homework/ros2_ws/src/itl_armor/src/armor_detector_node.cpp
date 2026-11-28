// ROS 2 节点：订阅相机原图 → 纯 OpenCV 检测 → 发布标注图、观测结构体与目标列表。
//
// 这个文件里只有三件事，一行算法都没有：
//   1) sensor_msgs/Image → cv::Mat（不拷贝像素，只借用 msg 的内存）
//   2) 调用 itl_armor::ArmorDetector
//   3) cv::Mat → sensor_msgs/Image，并填 ArmorArray / Detection2DArray
// 算法在 itl_armor_lib 里，可以用 test_detector 完全脱离 ROS 调参。
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#ifdef ITL_WITH_VISION_MSGS
#include <vision_msgs/msg/detection2_d.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <vision_msgs/msg/object_hypothesis_with_pose.hpp>
#endif

#include <geometry_msgs/msg/point32.hpp>
#include <itl_armor_msgs/msg/armor.hpp>
#include <itl_armor_msgs/msg/armor_array.hpp>

#include "itl_armor/detector.hpp"

namespace itl_armor
{

class ArmorDetectorNode : public rclcpp::Node
{
public:
  ArmorDetectorNode()
  : rclcpp::Node("armor_detector")
  {
    // ---- 话题 ----
    image_topic_ = declare_parameter<std::string>("image_topic", "/itl/camera/image_raw");
    annotated_topic_ = declare_parameter<std::string>("annotated_topic", "/itl/armor/image_annotated");
    number_topic_ = declare_parameter<std::string>("number_topic", "/itl/armor/image_number");
    targets_topic_ = declare_parameter<std::string>("targets_topic", "/itl/armor/targets");
    // 这是作业要求的「检测节点的输出」：四角点 + 颜色 + 置信度。
    // 单独成一个话题，是因为它的消费者和标注图完全不同
    //（标注图给人看，这个给 PnP / 跟踪 / 电控看），混在一起会让 rviz 里的图被
    // 「几 KB 的小消息」和「3.7 MB 的大图像」抢同一条带宽。
    observations_topic_ = declare_parameter<std::string>("observations_topic", "/itl/armor/observations");
    frame_id_override_ = declare_parameter<std::string>("frame_id_override", "");
    qos_reliability_ = declare_parameter<std::string>("qos_reliability", "best_effort");

    // ---- 留样 ----
    save_dir_ = declare_parameter<std::string>("save_dir", "");
    save_max_ = declare_parameter<int>("save_max", 0);
    save_debug_ = declare_parameter<bool>("save_debug", false);
    stats_period_s_ = declare_parameter<double>("stats_period_s", 2.0);

    // ---- 检测参数（全部可由命令行/参数文件覆盖，现场调参不用重编译） ----
    DetectorParams p;
    p.enemy_color = declare_parameter<std::string>("enemy_color", p.enemy_color);
    p.binary_threshold = declare_parameter<int>("binary_threshold", p.binary_threshold);
    p.auto_use_gap = declare_parameter<bool>("auto_use_gap", p.auto_use_gap);
    p.auto_use_percentile = declare_parameter<bool>("auto_use_percentile", p.auto_use_percentile);
    p.gap_width = declare_parameter<int>("gap_width", p.gap_width);
    p.min_brightness = declare_parameter<int>("min_brightness", p.min_brightness);
    p.max_brightness = declare_parameter<int>("max_brightness", p.max_brightness);
    p.rel_threshold = declare_parameter<double>("rel_threshold", p.rel_threshold);
    p.percentile = declare_parameter<double>("percentile", p.percentile);
    p.morph_kernel_h = declare_parameter<int>("morph_kernel_h", p.morph_kernel_h);
    p.morph_kernel_v = declare_parameter<int>("morph_kernel_v", p.morph_kernel_v);
    p.dilate = declare_parameter<bool>("dilate", p.dilate);
    p.min_area = static_cast<float>(declare_parameter<double>("min_area", p.min_area));
    p.max_area_ratio = static_cast<float>(declare_parameter<double>("max_area_ratio", p.max_area_ratio));
    p.min_length = static_cast<float>(declare_parameter<double>("min_length", p.min_length));
    p.min_aspect = static_cast<float>(declare_parameter<double>("min_aspect", p.min_aspect));
    p.max_aspect = static_cast<float>(declare_parameter<double>("max_aspect", p.max_aspect));
    p.min_fill_ratio = static_cast<float>(declare_parameter<double>("min_fill_ratio", p.min_fill_ratio));
    p.max_tilt_deg = static_cast<float>(declare_parameter<double>("max_tilt_deg", p.max_tilt_deg));
    p.max_angle_diff = static_cast<float>(declare_parameter<double>("max_angle_diff", p.max_angle_diff));
    p.max_length_diff_ratio = static_cast<float>(
      declare_parameter<double>("max_length_diff_ratio", p.max_length_diff_ratio));
    p.length_diff_abs_px = static_cast<float>(
      declare_parameter<double>("length_diff_abs_px", p.length_diff_abs_px));
    p.min_spacing_ratio = static_cast<float>(
      declare_parameter<double>("min_spacing_ratio", p.min_spacing_ratio));
    p.max_spacing_ratio = static_cast<float>(
      declare_parameter<double>("max_spacing_ratio", p.max_spacing_ratio));
    p.max_y_diff_ratio = static_cast<float>(
      declare_parameter<double>("max_y_diff_ratio", p.max_y_diff_ratio));
    p.min_center_distance = static_cast<float>(
      declare_parameter<double>("min_center_distance", p.min_center_distance));
    p.large_armor_spacing_ratio = static_cast<float>(
      declare_parameter<double>("large_armor_spacing_ratio", p.large_armor_spacing_ratio));
    p.number_roi_shrink_y = static_cast<float>(
      declare_parameter<double>("number_roi_shrink_y", p.number_roi_shrink_y));
    p.number_roi_shrink_x = static_cast<float>(
      declare_parameter<double>("number_roi_shrink_x", p.number_roi_shrink_x));
    number_width_ = declare_parameter<int>("number_width", 96);
    number_height_ = declare_parameter<int>("number_height", 64);

    // ---- 鲁棒性参数：光度校验 / 多档阈值 / 低照度增益 ----
    // 这几项默认值就是「实测最好」的那一组（216 张光照矩阵：检出 213、尺寸判对 213）。
    // 全部开成参数不是为了「让人调」，而是为了**能在现场关掉某一项做对照** ——
    // 「这个改进到底有没有用」必须能一次实验验证，不能只写在文档里。
    p.min_contrast = static_cast<float>(
      declare_parameter<double>("min_contrast", p.min_contrast));
    p.refine_extent = declare_parameter<bool>("refine_extent", p.refine_extent);
    p.max_contours_per_pass = declare_parameter<int>(
      "max_contours_per_pass", p.max_contours_per_pass);
    p.multi_pass = declare_parameter<bool>("multi_pass", p.multi_pass);
    p.ladder_pass_count = declare_parameter<int>("ladder_pass_count", p.ladder_pass_count);
    p.ladder_step = declare_parameter<double>("ladder_step", p.ladder_step);
    p.ladder_rescue_passes = declare_parameter<int>(
      "ladder_rescue_passes", p.ladder_rescue_passes);
    p.ladder_rescue_step = declare_parameter<double>(
      "ladder_rescue_step", p.ladder_rescue_step);
    p.auto_gain = declare_parameter<bool>("auto_gain", p.auto_gain);
    p.gain_trigger_gap = declare_parameter<int>("gain_trigger_gap", p.gain_trigger_gap);
    p.gain_target_gap = declare_parameter<int>("gain_target_gap", p.gain_target_gap);
    p.gain_max = declare_parameter<double>("gain_max", p.gain_max);

    // ---- 颜色判定 ----
    // 颜色类别现在是输出结构体里的一个字段（不是启动参数抄过来的），所以它的判据
    // 也必须能调：换了相机、换了镜头镀膜，红蓝的响应会偏，30 这个阈值不是普适的。
    p.color_margin = static_cast<float>(
      declare_parameter<double>("color_margin", p.color_margin));

    if (p.enemy_color != "red" && p.enemy_color != "blue") {
      // 参数非法就在构造时报错退出，不要带着错配置去处理图像。
      throw std::invalid_argument("enemy_color 只能是 red 或 blue，收到：" + p.enemy_color);
    }
    detector_ = std::make_unique<ArmorDetector>(p);

    // ---- QoS：图像是高频可丢数据，默认 best effort；目标数组也跟随图像，保持两端一致 ----
    rclcpp::QoS image_qos = rclcpp::SensorDataQoS();
    if (qos_reliability_ == "reliable") {
      image_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    }
    // 目标数组不是图像，用小的 KeepLast(10) 即可；可靠性跟图像保持一致，避免两端策略冲突。
    rclcpp::QoS target_qos(rclcpp::KeepLast(10));
    target_qos.reliability(qos_reliability_ == "reliable" ?
      RMW_QOS_POLICY_RELIABILITY_RELIABLE : RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);

    annotated_pub_ = create_publisher<sensor_msgs::msg::Image>(annotated_topic_, image_qos);
    number_pub_ = create_publisher<sensor_msgs::msg::Image>(number_topic_, target_qos);
    // 观测结构体：一帧一条，每帧都发（哪怕 armors 是空的）。
    // 「这一帧没检出」本身也是有信息量的观测 —— 下游要靠它区分「还没有目标」和
    // 「节点挂了 / 没收到图」。所以不发「空就不发」，而是发一条 armors 为空的消息。
    observations_pub_ = create_publisher<itl_armor_msgs::msg::ArmorArray>(
      observations_topic_, target_qos);
#ifdef ITL_WITH_VISION_MSGS
    // Detection2DArray 保留，但只作兼容（rviz2 的 Detection2D 显示插件只认它）。
    // 它装不下四角点：bbox 只有中心 + 轴对齐宽高，板子斜 30° 时这个盒子明显大于真实面积。
    // 需要角点就订阅 observations_topic_，不要从这里反推。
    targets_pub_ = create_publisher<vision_msgs::msg::Detection2DArray>(targets_topic_, target_qos);
#else
    RCLCPP_WARN(get_logger(), "本二进制编译时没有 vision_msgs，%s 不会发布", targets_topic_.c_str());
#endif

    // 订阅者的 QoS 必须与发布者「相容」，否则收不到任何消息（第二讲第五节第 7 条）。
    // 相机节点默认 best effort，这里也用 SensorDataQoS；要接 reliable 的源就加参数。
    // 用 rclcpp::QoS 存（SensorDataQoS 是它的子类，但反过来不能赋值给 SensorDataQoS）。
    // depth：SensorDataQoS 默认 KeepLast(5)。图像是「只用最新帧」的典型场景，
    // 保留 5 帧只会让积压的旧画面跟着排队（回调慢时越排越久，延迟一路上涨）。
    // 这里允许用 image_depth 参数覆盖，默认仍是 5 以保持与讲义一致的行为，
    // 调成 1 就是「只要最新帧，旧帧直接丢」。
    const int image_depth = declare_parameter<int>("image_depth", 5);
    rclcpp::QoS sub_qos = rclcpp::SensorDataQoS();
    sub_qos.keep_last(std::max(1, image_depth));
    if (qos_reliability_ == "reliable") {
      sub_qos = rclcpp::QoS(rclcpp::KeepLast(std::max(1, image_depth))).reliable();
    }
    // 订阅者必须是成员：写成局部变量，构造函数结束就被销毁，订阅随之取消，且不报错。
    subscription_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic_, sub_qos,
      std::bind(&ArmorDetectorNode::on_image, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "装甲板检测节点就绪：订阅 %s（enemy_color=%s）",
      image_topic_.c_str(), p.enemy_color.c_str());
    RCLCPP_INFO(get_logger(), "发布 观测=%s（四角点/颜色/置信度）", observations_topic_.c_str());
    RCLCPP_INFO(get_logger(), "发布 标注图=%s  数字图=%s", annotated_topic_.c_str(),
      number_topic_.c_str());
    if (!save_dir_.empty()) {
      RCLCPP_INFO(get_logger(), "留样目录=%s（最多 %d 帧）", save_dir_.c_str(), save_max_);
    }
    last_stats_at_ = std::chrono::steady_clock::now();
  }

private:
  // sensor_msgs/Image → cv::Mat。关键：不拷贝像素，只把 msg->data 的地址套进 Mat 头。
  // 所以返回的 Mat 只能在回调里用，msg 一释放它就悬空。
  cv::Mat to_mat(const sensor_msgs::msg::Image & msg) const
  {
    if (msg.encoding != "bgr8") {
      // 本工程只处理 bgr8。要接 mono8 得先做一次颜色近似，那属于「换了个问题」，
      // 宁可明确报错，也不要偷偷转成三通道假装支持（第三讲：不把假数据当真数据）。
      throw std::runtime_error("只支持 bgr8 编码，收到 " + msg.encoding +
              "（相机节点用 -p encoding:=bgr8）");
    }
    // step 是「相邻两行起点之间的字节数」，不一定等于 width×3（第三讲 1.4）。
    // cv::Mat 的构造函数第 5 个参数就是 step，必须把它传进去，行尾有填充时图像才不会斜切。
    return cv::Mat(static_cast<int>(msg.height), static_cast<int>(msg.width), CV_8UC3,
             const_cast<std::uint8_t *>(msg.data.data()), static_cast<std::size_t>(msg.step));
  }

  // cv::Mat → sensor_msgs/Image。这一步必须拷贝：Mat 自己的内存在函数返回后就不归我们管了。
  sensor_msgs::msg::Image to_msg(const cv::Mat & img, const std_msgs::msg::Header & header) const
  {
    sensor_msgs::msg::Image out;
    out.header = header;
    out.height = static_cast<std::uint32_t>(img.rows);
    out.width = static_cast<std::uint32_t>(img.cols);
    out.encoding = "bgr8";
    out.is_bigendian = false;
    out.step = static_cast<sensor_msgs::msg::Image::_step_type>(img.cols * img.elemSize());
    // 这里必须真的把像素拷进消息：img 可能是相机消息的内存视图，
    // 直接让 out.data 指向它，回调一结束这块内存就还给了 DDS 缓冲池（第三讲「缓冲区复用」）。
    // 本工程的图都是紧凑排列的（step == width×字节数），所以 data.assign 一次拷完即可。
    // 若哪天接进来带行尾填充的图像，这里要改成逐行拷贝并保持 out.step 为原 step。
    out.data.assign(img.data, img.data + img.total() * img.elemSize());
    return out;
  }

  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    ++received_;   // 收到即计数：用它和 detected_（处理完）对比，才能分开「没收到」和「收到了但慢」
    // 分段计时：只统计、不影响逻辑。ITL_PROFILE=1 时才累计，平时一个 steady_clock::now() 都不多调。
    // 为什么要加：端到端只有 5～20 fps，而算法单帧只要 4 ms，差了一个数量级。
    // 不量出来根本不知道时间花在「检测」还是「发布」上，只能瞎猜。
    const bool profiling = std::getenv("ITL_PROFILE") != nullptr;
    const auto t_enter = std::chrono::steady_clock::now();
    auto t_detect_end = t_enter;
    auto t_annot_end = t_enter;
    auto t_pub_end = t_enter;
    // 传输延迟：消息 header.stamp 是发布端打的，和回调进入时刻之差就是
    // 「这条消息在路上走了多久」。积压会让这个值一路变大，丢帧则不会。
    if (profiling && msg->header.stamp.sec != 0) {
      const int64_t stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
      const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
      const double lat_ms = static_cast<double>(now_ns - stamp_ns) / 1e6;
      if (lat_ms >= 0.0 && lat_ms < 1e5) {
        profile_latency_us_ += lat_ms * 1000.0;
        if (lat_ms > profile_latency_max_ms_) {
          profile_latency_max_ms_ = lat_ms;
        }
      }
    }
    try {
      const cv::Mat view = to_mat(*msg);

      // 检测：原始视图只读，不会被改动。
      // 对外用 observe()（四角点/颜色/置信度），内部诊断顺手接进 result
      // —— 两个输出出自**同一次**流水线，不存在「标注图上是 2 块、消息里是 1 块」。
      const auto t_detect_beg = std::chrono::steady_clock::now();
      DetectionResult result;
      const FrameObservation obs = detector_->observe(view, &result);
      t_detect_end = std::chrono::steady_clock::now();
      const double detect_ms = std::chrono::duration<double, std::milli>(
        t_detect_end - t_detect_beg).count();

      // 标注：clone 一份副本再画（讲义 2.3：直接赋值/ROI 都是浅拷贝，画在原图上会把
      // 框线写进像素，下一次检测就会把框线当图像结构）。
      // 把 obs 一起传进去，标注图上的角点与消息里的角点就是同一组数（同一份观测），
      // 而不是画的时候用内部结构、发的时候用对外结构 —— 那样两边会悄悄不一致。
      cv::Mat annotated = view.clone();
      detector_->annotate(annotated, result, &obs);
      t_annot_end = std::chrono::steady_clock::now();

      std_msgs::msg::Header header = msg->header;
      if (!frame_id_override_.empty()) {
        header.frame_id = frame_id_override_;
      }

      annotated_pub_->publish(to_msg(annotated, header));
      observations_pub_->publish(build_observations(obs, header, detect_ms));
#ifdef ITL_WITH_VISION_MSGS
      targets_pub_->publish(build_targets(result, header));
#endif
      t_pub_end = std::chrono::steady_clock::now();

      // 数字图：把这一帧所有装甲板的数字区域横向拼成一张图，方便 rviz 里一眼看全。
      // 一块板都没检测到时，这一帧不发数字图（没有结果就不制造结果）。
      if (!result.armors.empty()) {
        const auto numbers = detector_->extract_numbers(view, result, number_width_, number_height_);
        cv::Mat strip;
        for (const auto & n : numbers) {
          if (n.empty()) {
            continue;   // 切图失败（越界/退化）就跳过，不拿空图去拼
          }
          if (strip.empty()) {
            strip = n.clone();
          } else {
            cv::hconcat(strip, n, strip);
          }
        }
        if (!strip.empty()) {
          number_pub_->publish(to_msg(strip, header));
        }
      }

      if (!save_dir_.empty() && saved_ < save_max_) {
        save_sample(view, annotated, result, obs, header);
        ++saved_;
      }

      ++detected_;
      last_armor_count_ = static_cast<int>(obs.armors.size());
      last_threshold_ = obs.threshold_used;
      last_passes_ = obs.passes_run;
      last_gain_ = obs.gain;
    } catch (const std::exception & ex) {
      // 单帧失败（编码不对、图像为空）只记一次错，不把节点搞崩。
      // 但同一条错误日志不要每帧刷一次，否则真正的日志会被淹掉。
      if (++consecutive_failures_ <= 3) {
        RCLCPP_ERROR(get_logger(), "处理这一帧失败：%s", ex.what());
      }
      return;
    }
    consecutive_failures_ = 0;
    if (profiling) {
      const auto us = [](auto a, auto b) {
          return std::chrono::duration<double, std::micro>(b - a).count();
        };
      profile_detect_us_ += us(t_enter, t_detect_end);
      profile_annot_us_ += us(t_detect_end, t_annot_end);
      profile_pub_us_ += us(t_annot_end, t_pub_end);
      profile_tail_us_ += us(t_pub_end, std::chrono::steady_clock::now());
      ++profile_frames_;
    }
    log_stats_if_due();
  }

  // ---------------------------------------------------------------------------
  // 对外观测 → 消息
  // ---------------------------------------------------------------------------
  // 内部枚举与消息枚举**编号不同**，所以这里显式映射，不做 static_cast。
  //   内部 ArmorSize : Small=0 / Large=1 / Unknown=2
  //   消息 size_class: unknown=0 / small=1 / large=2
  // 为什么故意不一致：消息是给别人用的，「0 = 未初始化/未知」是最省心的默认值
  //（结构体零初始化后语义天然正确，不会出现「默认是 small」这种诡异现象）。
  // 代价就是必须有一层显式映射 —— 而如果这里偷懒直接强转，small(0) 会被下游读成
  // unknown(0)，编译不会报错、运行也不会崩，只是所有小装甲板都变成「未知」。
  // 这类静默错误只能靠「不写强转」这一条纪律挡住。
  static std::uint8_t to_msg_color(ArmorColor c)
  {
    switch (c) {
      case ArmorColor::Red: return 1;
      case ArmorColor::Blue: return 2;
      case ArmorColor::Unknown: break;
    }
    return 0;
  }

  static std::uint8_t to_msg_size_class(ArmorSize s)
  {
    switch (s) {
      case ArmorSize::Small: return 1;
      case ArmorSize::Large: return 2;
      case ArmorSize::Unknown: break;
    }
    return 0;
  }

  static void fill_quad(const std::array<cv::Point2f, 4> & src,
    std::array<geometry_msgs::msg::Point32, 4> & dst)
  {
    for (std::size_t i = 0; i < 4; ++i) {
      dst[i].x = src[i].x;
      dst[i].y = src[i].y;
      dst[i].z = 0.0f;   // 二维检测，z 恒为 0；位姿解算在第五讲用 PnP 另算
    }
  }

  // 阈值/档数/灯条数是 uint8 / uint16，观测里是 int。截断前先夹紧，
  // 免得某个参数被填成 1000 时在消息里变成一个看不懂的小数字。
  static std::uint8_t clamp_u8(int v)
  {
    return static_cast<std::uint8_t>(std::clamp(v, 0, 255));
  }

  itl_armor_msgs::msg::ArmorArray build_observations(const FrameObservation & obs,
    const std_msgs::msg::Header & header, double detect_ms) const
  {
    itl_armor_msgs::msg::ArmorArray array;
    array.header = header;
    array.light_bar_count = static_cast<std::uint16_t>(
      std::clamp(obs.light_bar_count, 0, 65535));
    array.threshold_used = clamp_u8(obs.threshold_used);
    array.passes_run = clamp_u8(obs.passes_run);
    array.gain = static_cast<float>(obs.gain);
    array.detect_ms = static_cast<float>(detect_ms);

    // obs.armors 已按置信度降序排好（在 observation.cpp 里排的，不是在这里排）：
    // 排序属于「这块板有多可信」的判断，是算法的一部分，应该和置信度在同一处决定，
    // 而不是散落在两个包之间。这里只做搬运，保证消息里的顺序与算法一致。
    array.armors.reserve(obs.armors.size());
    for (const auto & a : obs.armors) {
      itl_armor_msgs::msg::Armor m;
      m.header = header;
      fill_quad(a.corners, m.corners);
      m.color = to_msg_color(a.color);
      m.confidence = a.confidence;
      fill_quad(a.left_corners, m.left_bar_corners);
      fill_quad(a.right_corners, m.right_bar_corners);
      m.center.x = a.center.x;
      m.center.y = a.center.y;
      m.center.z = 0.0f;
      m.angle_deg = a.angle_deg;
      m.size_class = to_msg_size_class(a.size);
      m.spacing_px = a.spacing_px;
      m.spacing_ratio = a.spacing_ratio;
      m.mean_bar_length_px = a.mean_bar_length_px;
      m.bar_contrast = a.bar_contrast;
      m.color_rb = a.color_rb;
      m.evidence[0] = a.evidence.geometry;
      m.evidence[1] = a.evidence.photometric;
      m.evidence[2] = a.evidence.fill;
      m.evidence[3] = a.evidence.size_margin;
      m.evidence[4] = a.evidence.gap;
      m.threshold_used = clamp_u8(a.threshold_used);
      m.degraded = a.degraded;
      array.armors.push_back(std::move(m));
    }
    return array;
  }

#ifdef ITL_WITH_VISION_MSGS
  vision_msgs::msg::Detection2DArray build_targets(const DetectionResult & result,
    const std_msgs::msg::Header & header) const
  {
    vision_msgs::msg::Detection2DArray array;
    array.header = header;
    for (const auto & armor : result.armors) {
      const auto quad = armor.corners();
      // bbox 用四角点的轴对齐包围盒。Detection2D 的 bbox 本来就是「轴对齐」的，
      // 板子倾斜 30° 时这个盒子会明显比真实面积大 —— 需要精确四角点时，
      // 下游可以读 center 与 angle 自己还原（这两个字段是准的）。
      float min_x = quad[0].x;
      float max_x = quad[0].x;
      float min_y = quad[0].y;
      float max_y = quad[0].y;
      for (const auto & q : quad) {
        min_x = std::min(min_x, q.x);
        max_x = std::max(max_x, q.x);
        min_y = std::min(min_y, q.y);
        max_y = std::max(max_y, q.y);
      }

      vision_msgs::msg::Detection2D det;
      det.header = header;
      det.bbox.center.position.x = armor.center.x;
      det.bbox.center.position.y = armor.center.y;
      det.bbox.size_x = static_cast<double>(max_x - min_x);
      det.bbox.size_y = static_cast<double>(max_y - min_y);

      // 类别名用字符串（vision_msgs 的 class_id 就是字符串），不用 0/1/2 的魔法数字：
      // 下游看一眼就知道是 small 还是 large，不必去查一张对照表。
      vision_msgs::msg::ObjectHypothesisWithPose hyp;
      hyp.hypothesis.class_id = to_string(armor.size);
      hyp.hypothesis.score = armor.score;
      hyp.pose.pose.position.x = armor.center.x;
      hyp.pose.pose.position.y = armor.center.y;
      det.results.push_back(hyp);
      array.detections.push_back(det);
    }
    return array;
  }
#endif

  void save_sample(const cv::Mat & raw, const cv::Mat & annotated, const DetectionResult & result,
    const FrameObservation & obs, const std_msgs::msg::Header & header)
  {
    char stem[512];
    std::snprintf(stem, sizeof(stem), "%s/04_frame_%03d", save_dir_.c_str(), saved_);
    cv::imwrite(std::string(stem) + "_raw.png", raw);
    cv::imwrite(std::string(stem) + "_annotated.png", annotated);
    // 数字切图单独存，方便后续做识别时直接用
    const auto numbers = detector_->extract_numbers(raw, result, number_width_, number_height_);
    for (std::size_t i = 0; i < numbers.size(); ++i) {
      if (numbers[i].empty()) {
        continue;
      }
      char n[600];
      std::snprintf(n, sizeof(n), "%s_number_%02zu.png", stem, i);
      cv::imwrite(n, numbers[i]);
    }
    if (save_debug_) {
      DebugImages debug;
      debug.enabled = true;
      debug.max_saved = 1;
      (void)detector_->detect(raw, &debug);
      detector_->save_debug(debug, stem);
    }

    // 元数据：与图同源同帧（像素直接来自这一条消息），字段与第三讲的留样惯例一致。
    // 这里顺手把**发布出去的那份观测**原样写下来：留样是为了事后复盘，
    // 如果 .txt 里记的是内部结构、而消息里发的是对外结构，复盘时就会出现
    // 「图上明明判成 large，日志里是 small」这种无法解释的差异。
    std::ofstream meta(std::string(stem) + ".txt");
    meta << "source_topic: " << image_topic_ << "\n"
         << "resolution: " << raw.cols << "x" << raw.rows << "\n"
         << "encoding: bgr8\n"
         << "header.stamp_ns: " << rclcpp::Time(header.stamp).nanoseconds() << "\n"
         << "header.frame_id: " << header.frame_id << "\n"
         << "enemy_color: " << detector_->params().enemy_color << "\n"
         << "threshold_used: " << obs.threshold_used << "\n"
         << "threshold_otsu: " << result.threshold_otsu << "\n"
         << "passes_run: " << obs.passes_run << "\n"
         << "gain: " << obs.gain << "\n"
         << "light_bars: " << obs.light_bar_count << "\n"
         << "armors: " << obs.armors.size() << "\n";
    for (std::size_t i = 0; i < obs.armors.size(); ++i) {
      const auto & a = obs.armors[i];
      meta << "  armor_" << i << ": size=" << to_string(a.size)
           << " color=" << to_string(a.color)
           << " confidence=" << a.confidence
           << " center=(" << a.center.x << "," << a.center.y << ")"
           << " angle_deg=" << a.angle_deg
           << " spacing_ratio=" << a.spacing_ratio
           << " bar_len=" << a.mean_bar_length_px
           << " contrast=" << a.bar_contrast
           << " color_rb=" << a.color_rb
           << " degraded=" << (a.degraded ? 1 : 0) << "\n"
           << "    corners: ";
      for (const auto & c : a.corners) {
        meta << "(" << c.x << "," << c.y << ") ";
      }
      meta << "\n    evidence: geometry=" << a.evidence.geometry
           << " photometric=" << a.evidence.photometric
           << " fill=" << a.evidence.fill
           << " size_margin=" << a.evidence.size_margin
           << " gap=" << a.evidence.gap << "\n";
    }
    RCLCPP_INFO(get_logger(), "留样 %s_*.png（%zu 块装甲板）", stem, obs.armors.size());
  }

  void log_stats_if_due()
  {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now - last_stats_at_).count();
    if (elapsed < stats_period_s_) {
      return;
    }
    // 实测频率 = 这段时间成功处理的帧数 / 观测时长。不用定时器的期望值冒充实测值。
    const double fps = static_cast<double>(detected_ - last_stats_detected_) / elapsed;
    const double recv_fps = static_cast<double>(received_ - last_stats_received_) / elapsed;
    // 两个数字一起看才有意义：
    //   recv_fps 低  → 消息压根没到（发布端节奏或 QoS 不匹配）
    //   recv_fps 高而 fps 低 → 收到了但处理不过来（算法慢或积压）
    RCLCPP_INFO(get_logger(),
      "已处理 %llu 帧，实测 %.1f fps（收到 %.1f fps），当前 %d 块装甲板，"
      "阈值 %d（%d 档，增益 %.2fx）",
      static_cast<unsigned long long>(detected_), fps, recv_fps, last_armor_count_,
      last_threshold_, last_passes_, last_gain_);
    if (profile_frames_ > 0) {
      const double n = static_cast<double>(profile_frames_);
      RCLCPP_INFO(get_logger(),
        "  分段耗时（均值）：检测 %.2f ms / 标注 %.2f ms / 发布 %.2f ms / 收尾 %.2f ms"
        "；传输延迟 均值 %.1f ms 峰值 %.1f ms",
        profile_detect_us_ / n / 1000.0, profile_annot_us_ / n / 1000.0,
        profile_pub_us_ / n / 1000.0, profile_tail_us_ / n / 1000.0,
        profile_latency_us_ / n / 1000.0, profile_latency_max_ms_);
      profile_detect_us_ = profile_annot_us_ = profile_pub_us_ = profile_tail_us_ = 0.0;
      profile_latency_us_ = 0.0;
      profile_latency_max_ms_ = 0.0;
      profile_frames_ = 0;
    }
    last_stats_at_ = now;
    last_stats_detected_ = detected_;
    last_stats_received_ = received_;
  }

  // ---- 参数 ----
  std::string image_topic_;
  std::string annotated_topic_;
  std::string number_topic_;
  std::string targets_topic_;
  std::string observations_topic_;
  std::string frame_id_override_;
  std::string qos_reliability_;
  std::string save_dir_;
  int save_max_ = 0;
  bool save_debug_ = false;
  double stats_period_s_ = 2.0;
  // 分段计时的累加器（ITL_PROFILE=1 时才有值）
  double profile_detect_us_ = 0.0;
  double profile_annot_us_ = 0.0;
  double profile_pub_us_ = 0.0;
  double profile_tail_us_ = 0.0;
  double profile_latency_us_ = 0.0;
  double profile_latency_max_ms_ = 0.0;
  int profile_frames_ = 0;
  int number_width_ = 96;
  int number_height_ = 64;

  std::unique_ptr<ArmorDetector> detector_;

  // ---- 通信 ----
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;   // 必须长期持有
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr annotated_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr number_pub_;
  rclcpp::Publisher<itl_armor_msgs::msg::ArmorArray>::SharedPtr observations_pub_;
#ifdef ITL_WITH_VISION_MSGS
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr targets_pub_;
#endif

  // ---- 统计 ----
  std::uint64_t received_ = 0;
  std::uint64_t detected_ = 0;
  std::uint64_t last_stats_detected_ = 0;
  std::uint64_t last_stats_received_ = 0;
  int consecutive_failures_ = 0;
  int last_armor_count_ = 0;
  int last_threshold_ = 0;
  int last_passes_ = 0;
  double last_gain_ = 1.0;
  int saved_ = 0;
  std::chrono::steady_clock::time_point last_stats_at_{};
};

}  // namespace itl_armor

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  std::shared_ptr<itl_armor::ArmorDetectorNode> node;
  try {
    node = std::make_shared<itl_armor::ArmorDetectorNode>();
  } catch (const std::exception & ex) {
    fprintf(stderr, "参数错误：%s\n", ex.what());
    rclcpp::shutdown();
    return 2;
  }
  // 单线程 spin：检测在回调里同步做完。一帧几百微秒到几毫秒，比图像到达间隔短得多，
  // 不值得为此起多线程/多回调组，反而会引入「同一帧被两个回调同时处理」的并发问题。
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
