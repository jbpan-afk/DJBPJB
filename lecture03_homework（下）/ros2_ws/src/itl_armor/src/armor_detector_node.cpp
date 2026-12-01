// ROS 2 节点：订阅相机原图 → 调用无状态检测库 → 发布标注图与结构化检测消息。
//
// 这个文件里只有四件事，一行算法都没有：
//   1) 输入校验：sensor_msgs/Image 的宽高/step/编码是否自洽（讲义 6.2 第 2 条）
//   2) sensor_msgs/Image → cv::Mat（不拷贝像素，只借用 msg 的内存）
//   3) 调用 itl_armor::ArmorDetector（与离线程序同一份库、同一套参数）
//   4) cv::Mat → sensor_msgs/Image，观测 → itl_armor_msgs/ArmorArray
//
// 运行契约（讲义 6.3 的状态表）在这个文件里逐条落实，见 on_image() 里的四段注释。
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <geometry_msgs/msg/point32.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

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
    // 这是本周作业要求的输出：一帧一条，四角点 + 颜色 + 大/小。
    // 单独成一个话题，是因为它的消费者和标注图完全不同
    //（标注图给人看，这个给 PnP / 跟踪 / 电控看）。
    observations_topic_ = declare_parameter<std::string>("observations_topic", "/itl/armor/observations");
    frame_id_override_ = declare_parameter<std::string>("frame_id_override", "");

    // ---- 留样 ----
    save_dir_ = declare_parameter<std::string>("save_dir", "");
    save_max_ = declare_parameter<int>("save_max", 0);
    stats_period_s_ = declare_parameter<double>("stats_period_s", 2.0);

    // ---- 检测参数（全部可由参数文件覆盖，现场调参不用重编译）----
    // 键名与 tools/offline_detect.cpp 的 ParamLoader 完全一致 —— 同一个 YAML
    // 既能给节点起，也能给离线程序用，这是「现场留样、离线复跑」能对上的前提。
    DetectorParams p;
    p.detect_red = declare_parameter<bool>("detect_red", p.detect_red);
    p.detect_blue = declare_parameter<bool>("detect_blue", p.detect_blue);
    p.min_color_margin = static_cast<float>(
      declare_parameter<double>("min_color_margin", p.min_color_margin));
    p.binary_threshold = declare_parameter<int>("binary_threshold", p.binary_threshold);
    p.auto_use_gap = declare_parameter<bool>("auto_use_gap", p.auto_use_gap);
    p.auto_use_percentile = declare_parameter<bool>("auto_use_percentile", p.auto_use_percentile);
    p.gap_width = declare_parameter<int>("gap_width", p.gap_width);
    p.min_brightness = declare_parameter<int>("min_brightness", p.min_brightness);
    p.max_brightness = declare_parameter<int>("max_brightness", p.max_brightness);
    p.rel_threshold = declare_parameter<double>("rel_threshold", p.rel_threshold);
    p.percentile = declare_parameter<double>("percentile", p.percentile);
    p.cluster_top_frac = declare_parameter<double>("cluster_top_frac", p.cluster_top_frac);
    p.cluster_top_min_px = declare_parameter<double>(
      "cluster_top_min_px", p.cluster_top_min_px);
    p.morph_kernel_h = declare_parameter<int>("morph_kernel_h", p.morph_kernel_h);
    p.morph_kernel_v = declare_parameter<int>("morph_kernel_v", p.morph_kernel_v);
    p.dilate = declare_parameter<bool>("dilate", p.dilate);
    // 这两个键曾经只在离线程序里认，yaml 里写了、节点却不声明 —— 结果节点启动直接报
    // 「参数未声明」，而离线程序跑得好好的。凡是写进 config/armor.yaml 的键，
    // 两边都必须声明，这是「同一套参数」的字面含义。
    p.morph_variants = declare_parameter<bool>("morph_variants", p.morph_variants);
    p.thin_threshold_gain = declare_parameter<double>(
      "thin_threshold_gain", p.thin_threshold_gain);
    p.min_area = static_cast<float>(declare_parameter<double>("min_area", p.min_area));
    p.max_area_ratio = static_cast<float>(
      declare_parameter<double>("max_area_ratio", p.max_area_ratio));
    p.min_length = static_cast<float>(declare_parameter<double>("min_length", p.min_length));
    p.min_aspect = static_cast<float>(declare_parameter<double>("min_aspect", p.min_aspect));
    p.max_aspect = static_cast<float>(declare_parameter<double>("max_aspect", p.max_aspect));
    p.min_fill_ratio = static_cast<float>(
      declare_parameter<double>("min_fill_ratio", p.min_fill_ratio));
    p.max_tilt_deg = static_cast<float>(
      declare_parameter<double>("max_tilt_deg", p.max_tilt_deg));
    p.min_contrast = static_cast<float>(
      declare_parameter<double>("min_contrast", p.min_contrast));
    p.max_contours_per_pass = declare_parameter<int>(
      "max_contours_per_pass", p.max_contours_per_pass);
    p.refine_extent = declare_parameter<bool>("refine_extent", p.refine_extent);
    p.max_angle_diff = static_cast<float>(
      declare_parameter<double>("max_angle_diff", p.max_angle_diff));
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
    p.use_digit_evidence = declare_parameter<bool>("use_digit_evidence", p.use_digit_evidence);
    p.digit_min_brightness = static_cast<float>(
      declare_parameter<double>("digit_min_brightness", p.digit_min_brightness));
    p.digit_min_contrast = static_cast<float>(
      declare_parameter<double>("digit_min_contrast", p.digit_min_contrast));
    p.digit_min_area_frac = static_cast<float>(
      declare_parameter<double>("digit_min_area_frac", p.digit_min_area_frac));
    p.digit_max_aspect = static_cast<float>(
      declare_parameter<double>("digit_max_aspect", p.digit_max_aspect));
    p.armor_nms_iou = static_cast<float>(
      declare_parameter<double>("armor_nms_iou", p.armor_nms_iou));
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
    p.number_roi_shrink_y = static_cast<float>(
      declare_parameter<double>("number_roi_shrink_y", p.number_roi_shrink_y));
    p.number_roi_shrink_x = static_cast<float>(
      declare_parameter<double>("number_roi_shrink_x", p.number_roi_shrink_x));
    detector_ = std::make_unique<ArmorDetector>(p);

    // ---- QoS ----
    // 订阅原图：显式 keep_last(1)。
    // 【为什么必须是 1，而不是 SensorDataQoS 默认的 5 或示例里的 10】
    // 单线程执行器下，前一次回调没结束时新帧会在队列里等；处理慢于采集时队列填满，
    // 下一次取出的总是「最旧的那一帧」。稳态端到端延迟约 (N−1)·T_cam + t_proc：
    // 相机 20 ms、回调 45 ms 时，深度 1 → 45～65 ms，深度 4 → 105～125 ms，
    // 深度 10 → 225～245 ms（讲义 6.3 的实测量，与公式一致）。
    // 对实时感知来说过期旧帧没有使用价值，宁可丢掉也要始终处理最新画面。
    auto image_qos = rclcpp::SensorDataQoS().keep_last(1);
    // 结构化观测不是图像，数据量小、丢一条不影响闭环，用默认 best effort + 小队列。
    auto obs_qos = rclcpp::SensorDataQoS().keep_last(10);

    annotated_pub_ = create_publisher<sensor_msgs::msg::Image>(annotated_topic_, image_qos);
    observations_pub_ = create_publisher<itl_armor_msgs::msg::ArmorArray>(
      observations_topic_, obs_qos);
    subscription_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic_, image_qos,
      std::bind(&ArmorDetectorNode::on_image, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "装甲板检测节点就绪：订阅 %s（QoS keep_last(1), bgr8）",
      image_topic_.c_str());
    RCLCPP_INFO(get_logger(), "发布 检测消息=%s  标注图=%s", observations_topic_.c_str(),
      annotated_topic_.c_str());
    RCLCPP_INFO(get_logger(), "检测颜色：%s%s；大/小分界 %.2f；数字证据 %s",
      p.detect_red ? "red" : "", p.detect_blue ? " blue" : "",
      p.large_armor_spacing_ratio, p.use_digit_evidence ? "on" : "off");
    if (!save_dir_.empty()) {
      RCLCPP_INFO(get_logger(), "留样目录=%s（最多 %d 帧）", save_dir_.c_str(), save_max_);
    }
    last_stats_at_ = std::chrono::steady_clock::now();
  }

private:
  // ---------------------------------------------------------------------------
  // 输入校验 + 零拷贝视图
  // ---------------------------------------------------------------------------
  // sensor_msgs/Image → cv::Mat。关键：不拷贝像素，只把 msg->data 的地址套进 Mat 头。
  // 所以返回的 Mat 只能在回调里用，msg 一释放它就悬空。
  cv::Mat to_mat(const sensor_msgs::msg::Image & msg) const
  {
    // 讲义 6.2 第 1 条：toCvShare(msg, "bgr8") 直接信任 encoding 字段。
    // 相机若把 RGB 字节序标成 bgr8，这里不会报错，只会红蓝整体颠倒。
    // 本节点只接受 bgr8，别的编码明确报错 —— 宁可拒绝，也不要偷偷转成三通道假装支持。
    if (msg.encoding != "bgr8") {
      throw std::runtime_error("只支持 bgr8 编码，收到 " + msg.encoding +
              "（相机节点请设 encoding:=bgr8）");
    }
    // 讲义 6.2 第 2 条：宽高、step 与数据长度不匹配会抛异常；宽高为 0 会得到空 Mat。
    // 这两种情况都必须当作「输入异常」跳过，不能当成「无目标」发布空数组。
    if (msg.width == 0 || msg.height == 0) {
      throw std::runtime_error("图像宽或高为 0（空图），不是有效的 I");
    }
    const std::size_t need = static_cast<std::size_t>(msg.step) * msg.height;
    if (msg.step < static_cast<std::uint32_t>(msg.width) * 3u || msg.data.size() < need) {
      throw std::runtime_error("图像缓冲区长度与宽高/step 不一致（step=" +
              std::to_string(msg.step) + "，data=" + std::to_string(msg.data.size()) + "）");
    }
    return cv::Mat(static_cast<int>(msg.height), static_cast<int>(msg.width), CV_8UC3,
             const_cast<std::uint8_t *>(msg.data.data()), static_cast<std::size_t>(msg.step));
  }

  // cv::Mat → sensor_msgs/Image。这一步必须拷贝：Mat 的内存来自相机消息的缓冲区，
  // 回调一结束就还给了 DDS 缓冲池。
  sensor_msgs::msg::Image to_msg(const cv::Mat & img, const std_msgs::msg::Header & header) const
  {
    sensor_msgs::msg::Image out;
    // 讲义 6.2 第 4 条：严格透传 header，不要替换为 now()。
    // stamp 记录图像采集时刻，下游的位姿估计与延迟测量都依赖它。
    out.header = header;
    out.height = static_cast<std::uint32_t>(img.rows);
    out.width = static_cast<std::uint32_t>(img.cols);
    out.encoding = "bgr8";
    out.is_bigendian = false;
    out.step = static_cast<sensor_msgs::msg::Image::_step_type>(img.cols * img.elemSize());
    out.data.assign(img.data, img.data + img.total() * img.elemSize());
    return out;
  }

  // ---------------------------------------------------------------------------
  // 回调
  // ---------------------------------------------------------------------------
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    ++received_;
    const auto t_enter = std::chrono::steady_clock::now();
    auto t_detect_end = t_enter;
    auto t_pub_end = t_enter;

    std::unique_ptr<cv::Mat> view_holder;
    try {
      view_holder = std::make_unique<cv::Mat>(to_mat(*msg));
    } catch (const std::exception & ex) {
      // 状态 4：图像为空 / 编码不对 / 缓冲区不自洽 → 记错误日志，**不发布任何东西**。
      // 把它发成「空数组」是错的：那等于告诉下游「这一帧画面里没有目标」，
      // 而真相是「这一帧根本没有可用的图像」。
      if (++consecutive_failures_ <= 3) {
        RCLCPP_ERROR(get_logger(), "丢弃这一帧：%s", ex.what());
      }
      return;
    }

    // 检测：原图视图只读，不会被改动（核心库对输入是 const）。
    const auto t_detect_beg = std::chrono::steady_clock::now();
    DetectionResult result;
    FrameObservation obs;
    try {
      obs = detector_->observe(*view_holder, &result);
    } catch (const std::exception & ex) {
      if (++consecutive_failures_ <= 3) {
        RCLCPP_ERROR(get_logger(), "检测失败：%s", ex.what());
      }
      return;
    }
    t_detect_end = std::chrono::steady_clock::now();
    const double detect_ms = std::chrono::duration<double, std::milli>(
      t_detect_end - t_detect_beg).count();
    RCLCPP_DEBUG(get_logger(), "检测耗时 %.2f ms（阈值 %d，%d 档，%d 根灯条 → %zu 块板）",
      detect_ms, result.threshold_used, result.passes_run,
      static_cast<int>(result.light_bars.size()), obs.armors.size());

    // 标注：clone 一份副本再画。讲义 6.2 第 3 条：输入本身就是 bgr8 时 toCvShare
    // 不拷贝像素，view->image 直接指向消息内存，const 挡不住 OpenCV 的绘图函数原地写像素。
    cv::Mat marked = view_holder->clone();
    detector_->annotate(marked, result, &obs);

    std_msgs::msg::Header header = msg->header;
    if (!frame_id_override_.empty()) {
      header.frame_id = frame_id_override_;
    }

    // 状态 1、2：有效新帧一律发布「标注图 + 检测消息」两件东西。
    // 检出 n≥1 时消息里 n 个实例；n=0 时消息的 armors 为空数组、标注图上没有任何框。
    // 注意 n=0 时也要发 —— 「这一帧没有目标」是一条观测，不是「什么都不发」。
    annotated_pub_->publish(to_msg(marked, header));
    observations_pub_->publish(build_message(obs, header));
    t_pub_end = std::chrono::steady_clock::now();

    // 同帧留样：讲义 6.2 第 5 条 —— 必须在**同一次回调**里成对写出
    // 原图、结果图、检测消息与 header。分两个终端先后截屏极易错帧。
    // 写一张 PNG 是几十毫秒的量级，所以只在触发留样时执行，绝不逐帧写盘。
    if (!save_dir_.empty() && saved_ < save_max_) {
      save_sample(*view_holder, marked, obs, header);
      ++saved_;
    }

    ++detected_;
    consecutive_failures_ = 0;
    last_armor_count_ = static_cast<int>(obs.armors.size());
    last_threshold_ = obs.threshold_used;
    last_bar_count_ = obs.light_bar_count;

    // 端到端延迟：检测结果发出时刻 − 该帧 header.stamp（采集时刻）。
    // 这是讲义 6.3 定义的 L，也是 `ros2 topic delay` 测的那个量。
    if (msg->header.stamp.sec != 0) {
      const int64_t stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
      const int64_t now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
      const double lat_ms = static_cast<double>(now_ns - stamp_ns) / 1e6;
      if (lat_ms >= 0.0 && lat_ms < 1e5) {
        latency_sum_ms_ += lat_ms;
        latency_max_ms_ = std::max(latency_max_ms_, lat_ms);
        ++latency_n_;
      }
    }
    proc_sum_ms_ += std::chrono::duration<double, std::milli>(t_pub_end - t_enter).count();
    ++proc_n_;
    log_stats_if_due();
  }

  // ---------------------------------------------------------------------------
  // 观测 → 消息
  // ---------------------------------------------------------------------------
  static std::uint8_t to_msg_color(ArmorColor c)
  {
    switch (c) {
      case ArmorColor::Red: return itl_armor_msgs::msg::Armor::RED;
      case ArmorColor::Blue: return itl_armor_msgs::msg::Armor::BLUE;
      case ArmorColor::Unknown: break;
    }
    return itl_armor_msgs::msg::Armor::RED;   // 理论上到不了：Unknown 在配对前就被拒了
  }

  // 内部枚举与消息常量**编号不同**，所以这里显式映射，不做 static_cast。
  // 内部 ArmorSize : Small=0 / Large=1 / Unknown=2；消息里 Small=0 / Large=1 / Unknown=2
  // 恰好一致 —— 但不写强转是纪律：一旦哪天内部枚举插了一个值，强转会让所有下游静默错位。
  static std::uint8_t to_msg_size(ArmorSize s)
  {
    switch (s) {
      case ArmorSize::Small: return itl_armor_msgs::msg::Armor::SMALL;
      case ArmorSize::Large: return itl_armor_msgs::msg::Armor::LARGE;
      case ArmorSize::Unknown: break;
    }
    return itl_armor_msgs::msg::Armor::UNKNOWN;
  }

  itl_armor_msgs::msg::ArmorArray build_message(const FrameObservation & obs,
    const std_msgs::msg::Header & header) const
  {
    itl_armor_msgs::msg::ArmorArray array;
    array.header = header;
    array.light_bar_count = static_cast<std::uint16_t>(
      std::clamp(obs.light_bar_count, 0, 65535));
    array.armors.reserve(obs.armors.size());
    for (const auto & a : obs.armors) {
      itl_armor_msgs::msg::Armor m;
      m.header = header;
      m.color = to_msg_color(a.color);
      m.size_class = to_msg_size(a.size);
      for (std::size_t i = 0; i < 4; ++i) {
        // z 恒为 0：二维检测没有深度，第四讲的 PnP 才给出三维位姿。
        m.corners[i].x = a.corners[i].x;
        m.corners[i].y = a.corners[i].y;
        m.corners[i].z = 0.0f;
      }
      array.armors.push_back(std::move(m));
    }
    return array;
  }

  // ---------------------------------------------------------------------------
  // 同帧留样
  // ---------------------------------------------------------------------------
  void save_sample(const cv::Mat & raw, const cv::Mat & marked, const FrameObservation & obs,
    const std_msgs::msg::Header & header)
  {
    char stem[512];
    std::snprintf(stem, sizeof(stem), "%s/frame_%03d", save_dir_.c_str(), saved_);
    cv::imwrite(std::string(stem) + "_raw.png", raw);
    cv::imwrite(std::string(stem) + "_marked.png", marked);
    // 数字 ROI 单独存，只为事后检查四角点切得正不正（本周不做数字识别）。
    std::ofstream meta(std::string(stem) + ".txt");
    meta << "# 与 frame_XXX_raw.png 同帧的检测消息（原样写出，便于离线复跑比对）\n"
         << "header:\n"
         << "  stamp: " << rclcpp::Time(header.stamp).nanoseconds() << "  # 纳秒\n"
         << "  frame_id: " << header.frame_id << "\n"
         << "source_topic: " << image_topic_ << "\n"
         << "resolution: " << raw.cols << "x" << raw.rows << "\n"
         << "encoding: bgr8\n"
         << "armor_array:\n"
         << "  light_bar_count: " << obs.light_bar_count << "\n"
         << "  armors:\n";
    for (std::size_t i = 0; i < obs.armors.size(); ++i) {
      const auto & a = obs.armors[i];
      meta << "    - color: " << to_string(a.color) << "\n"
           << "      size_class: " << to_string(a.size) << "\n"
           << "      corners:\n";
      for (std::size_t c = 0; c < a.corners.size(); ++c) {
        meta << "        - [" << a.corners[c].x << ", " << a.corners[c].y << "]\n";
      }
      // 内部诊断（不属于消息字段，单独标注，避免和契约字段混在一起）
      meta << "      # diag: confidence=" << a.confidence
           << " spacing_ratio=" << a.spacing_ratio
           << " digit_score=" << a.digit_score << "\n";
    }
    RCLCPP_INFO(get_logger(), "留样 %s_*.png / .txt（%zu 块装甲板）", stem, obs.armors.size());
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
    const double proc_ms = proc_n_ > 0 ? proc_sum_ms_ / static_cast<double>(proc_n_) : 0.0;
    const double lat_ms = latency_n_ > 0 ? latency_sum_ms_ / static_cast<double>(latency_n_) : 0.0;
    // 两个频率一起看才有意义：
    //   recv_fps 低            → 消息压根没到（发布端节奏或 QoS 不匹配）
    //   recv 高而 fps 低       → 收到了但处理不过来（算法慢或积压）
    RCLCPP_INFO(get_logger(),
      "已处理 %llu 帧，实测 %.1f fps（收到 %.1f fps），当前 %d 块装甲板 / %d 根灯条，"
      "阈值 %d，单帧 %.2f ms，端到端延迟 均值 %.1f ms 峰值 %.1f ms",
      static_cast<unsigned long long>(detected_), fps, recv_fps, last_armor_count_,
      last_bar_count_, last_threshold_, proc_ms, lat_ms, latency_max_ms_);
    last_stats_at_ = now;
    last_stats_detected_ = detected_;
    last_stats_received_ = received_;
    proc_sum_ms_ = 0.0;
    proc_n_ = 0;
    latency_sum_ms_ = 0.0;
    latency_max_ms_ = 0.0;
    latency_n_ = 0;
  }

  // ---- 参数 ----
  std::string image_topic_;
  std::string annotated_topic_;
  std::string observations_topic_;
  std::string frame_id_override_;
  std::string save_dir_;
  int save_max_ = 0;
  double stats_period_s_ = 2.0;

  std::unique_ptr<ArmorDetector> detector_;

  // ---- 通信 ----
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;   // 必须长期持有
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr annotated_pub_;
  rclcpp::Publisher<itl_armor_msgs::msg::ArmorArray>::SharedPtr observations_pub_;

  // ---- 统计 ----
  std::uint64_t received_ = 0;
  std::uint64_t detected_ = 0;
  std::uint64_t last_stats_detected_ = 0;
  std::uint64_t last_stats_received_ = 0;
  double proc_sum_ms_ = 0.0;
  int proc_n_ = 0;
  double latency_sum_ms_ = 0.0;
  double latency_max_ms_ = 0.0;
  int latency_n_ = 0;
  int consecutive_failures_ = 0;
  int last_armor_count_ = 0;
  int last_bar_count_ = 0;
  int last_threshold_ = 0;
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
    std::fprintf(stderr, "参数错误：%s\n", ex.what());
    rclcpp::shutdown();
    return 2;
  }
  // 单线程 spin：检测在回调里同步做完，比图像到达间隔短得多，
  // 不值得起多线程 —— 反而会引入「同一帧被两个回调同时处理」的并发问题。
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
