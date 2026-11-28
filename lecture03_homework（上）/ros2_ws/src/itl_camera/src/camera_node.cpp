// 相机节点：从工业相机连续取帧，把「未标注的原图」发布成 sensor_msgs/msg/Image。
// 结构上只有三件事：选数据源（camera_source）、取帧线程、组帧并发布。
// 所有厂商相关的东西都在 camera_source 后面，本文件里搜不到任何 SDK 名字。
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "itl_camera/camera_source.hpp"

namespace itl_camera
{

class CameraNode : public rclcpp::Node
{
public:
  CameraNode()
  : rclcpp::Node("camera_node")
  {
    // 参数全部走 ROS 参数，现场改阈值/改话题不用重新编译。
    topic_ = declare_parameter<std::string>("topic", "/itl/camera/image_raw");
    frame_id_ = declare_parameter<std::string>("frame_id", "camera_optical_frame");
    source_kind_ = declare_parameter<std::string>("source", "auto");
    timeout_ms_ = declare_parameter<int>("timeout_ms", 500);
    save_frame_path_ = declare_parameter<std::string>("save_frame", "");
    save_frame_count_ = declare_parameter<int>("save_frame_count", 1);
    stats_period_s_ = declare_parameter<double>("stats_period_s", 2.0);
    max_consecutive_errors_ = declare_parameter<int>("max_consecutive_errors", 20);
    const std::string qos_kind = declare_parameter<std::string>("qos_reliability", "best_effort");

    // ---- 采集参数打包给数据源 ----
    // 存成成员而不是局部变量：start() 还要用同一份，避免在 start() 里重新 get_parameter
    // 一遍（读两次很容易出现「改了一处忘了另一处」的不一致）。
    options_.serial = declare_parameter<std::string>("serial", "");
    options_.exposure_us = declare_parameter<int>("exposure_us", -1);
    options_.gain_db = declare_parameter<double>("gain_db", -1.0);
    options_.fps = declare_parameter<double>("fps", 30.0);
    options_.timeout_ms = timeout_ms_;
    options_.trigger_mode = declare_parameter<int>("trigger_mode", -1);
    options_.replay_dir = declare_parameter<std::string>("replay_dir", "");

    const std::string enc = declare_parameter<std::string>("encoding", "bgr8");
    if (enc == "mono8") {
      options_.encoding = PixelEncoding::Mono8;
    } else if (enc == "bgr8") {
      options_.encoding = PixelEncoding::Bgr8;
    } else {
      throw std::invalid_argument("参数 encoding 只能是 bgr8 或 mono8，收到：" + enc);
    }

    // ---- QoS ----
    // 图像是「高频、可丢」的数据：相机 30 fps，订阅者偶尔慢一拍时，
    // 丢掉旧帧比积压一队列过期画面更好，所以默认 SensorDataQoS（best effort + keep_last 5）。
    // 需要「一帧不丢」（比如录包）时用 qos_reliability:=reliable。
    if (qos_kind == "reliable") {
      // 这个 lambda 只做一件事：构造一份可靠 QoS。
      // 放在这里（而不是内联到 create_publisher 的参数里）是为了让队列深度有个名字可改。
      const auto make_reliable_qos = []() {
        rclcpp::QoS q(rclcpp::KeepLast(10));   // 深度 10：比一拍积压略大，又不至于堆一长串
        q.reliable();
        return q;
      };
      publisher_ = create_publisher<sensor_msgs::msg::Image>(topic_, make_reliable_qos());
    } else {
      publisher_ = create_publisher<sensor_msgs::msg::Image>(topic_, rclcpp::SensorDataQoS());
    }

    RCLCPP_INFO(
      get_logger(), "数据源类型=%s；本二进制可用后端：%s", source_kind_.c_str(),
      join(available_backends()).c_str());
  }

  ~CameraNode() override
  {
    stop();   // 保证任何退出路径（含异常）都关掉相机
  }

  // 打开相机并启动取帧线程。返回 false 时节点不应该 spin。
  bool start()
  {
    std::string err;
    source_ = make_source(source_kind_, options_, err);
    if (!source_) {
      RCLCPP_ERROR(get_logger(), "打开相机失败：%s", err.c_str());
      return false;
    }

    RCLCPP_INFO(get_logger(), "相机已打开：%s", source_->name().c_str());
    RCLCPP_INFO(get_logger(), "设备信息：%s", source_->detail().c_str());
    RCLCPP_INFO(
      get_logger(), "开始采集，发布 %s（%s）", topic_.c_str(), encoding_name(options_.encoding));

    running_ = true;
    last_stats_at_ = std::chrono::steady_clock::now();
    capture_thread_ = std::thread(&CameraNode::capture_loop, this);
    return true;
  }

  // 停采集 + 关设备。幂等：析构、正常退出、异常退出都可能调到。
  void stop()
  {
    running_ = false;
    if (capture_thread_.joinable()) {
      // join 会等到本轮 grab 返回（最长 timeout_ms）。这就是 Ctrl+C 偶尔要等一下的原因。
      // 用 joinable() 而不是「running_ 是否由 true 变成 false」来判断要不要 join：
      // 取帧线程自己失败退出时 running_ 已经是 false，但线程仍然需要被 join。
      capture_thread_.join();
    }
    if (source_) {
      source_->close();
      RCLCPP_INFO(get_logger(), "相机已释放");
      source_.reset();
    }
  }

private:
  void capture_loop()
  {
    Frame frame;
    while (running_) {
      const auto status = source_->grab(frame, timeout_ms_);
      if (status == GrabStatus::Timeout) {
        ++timeouts_;
        // 超时是正常事件（例如相机在等外部触发），但连续几百次就说明配置有问题。
        // 每次只记一行，且最多每秒一行，避免日志被刷爆。
        const auto now = std::chrono::steady_clock::now();
        if (now - last_timeout_log_ > std::chrono::seconds(1)) {
          last_timeout_log_ = now;
          RCLCPP_WARN(
            get_logger(), "抓帧超时（累计 %llu 次）：没有新帧到来，本拍不发布任何消息",
            static_cast<unsigned long long>(timeouts_.load()));
        }
        continue;
      }
      if (status == GrabStatus::Error) {
        ++errors_;
        ++consecutive_errors_;
        if (consecutive_errors_ >= max_consecutive_errors_) {
          RCLCPP_ERROR(
            get_logger(), "连续 %d 次抓帧失败，判定链路断开，节点退出", consecutive_errors_.load());
          running_ = false;
          // 从工作线程调用 shutdown 是允许的：spin 会因此返回。
          rclcpp::shutdown();
          break;
        }
        // 单次失败（偶发丢包）不值得退出，歇 100 ms 再试。
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        continue;
      }

      consecutive_errors_ = 0;
      publish_frame(frame);
    }
  }

  void publish_frame(Frame & frame)
  {
    // 时间戳：相机/SDK 给了 epoch 时间就用它（更接近「曝光发生的时刻」），
    // 否则（迈德威视的 uiTimeStamp 是上电后毫秒数）用本进程收到该帧的系统时间。
    // 两种来源都会写进日志和留样元数据，不会混在一起说不清。
    const bool from_camera = frame.stamp_from_camera && frame.stamp_ns != 0;
    const int64_t stamp_ns = from_camera
      ? static_cast<int64_t>(frame.stamp_ns)
      : now_ns();

    auto msg = std::make_unique<sensor_msgs::msg::Image>();
    msg->header.stamp = rclcpp::Time(stamp_ns, RCL_SYSTEM_TIME);
    msg->header.frame_id = frame_id_;
    msg->height = frame.height;
    msg->width = frame.width;
    msg->encoding = encoding_name(frame.encoding);
    msg->is_bigendian = false;
    // step 是一行占多少字节。这里的数据是紧凑的，所以 step = width × 每像素字节数。
    // 讲义 1.4 的反例：2×2 的 bgr8 若每行留 2 字节对齐填充，step 会是 8 而不是 6，
    // 数据总长 16 而不是 12 —— 填错 step 的典型现象就是图像斜切、行错位。
    msg->step = frame.width * static_cast<std::uint32_t>(bytes_per_pixel(frame.encoding));
    // 用 move 而不是拷贝：SDK 缓冲区已经拷进 frame 一次了，这里再拷一遍纯属浪费内存带宽。
    msg->data = std::move(frame.data);

    // 全黑帧与超时必须分开看：取帧成功但像素全零，说明链路通了，问题在镜头/曝光/光圈。
    // any_of 的 lambda 就是「有没有任何一个非零字节」的判定，只做一次读取，不改数据。
    const bool all_black = std::none_of(
      msg->data.begin(), msg->data.end(), [](std::uint8_t v) { return v != 0; });
    if (all_black && black_frames_++ == 0) {
      RCLCPP_WARN(
        get_logger(), "收到全黑帧：数据链路是通的，先查镜头盖/光圈/曝光时间，而不是查取流代码");
    }

    // 注意：这里发布的是 *msg 的引用而不是 move(msg)。
    // 发布之后还要用同一份 msg 写留样文件，参数里不能把所有权交出去。
    publisher_->publish(*msg);
    ++published_;

    if (!save_frame_path_.empty() && saved_count_ < save_frame_count_) {
      save_frame(*msg, from_camera);
      ++saved_count_;
    }

    log_stats_if_due();
  }

  // 把「刚发布的那一帧」原样存成 PNG，并在旁边写一份元数据。
  // 关键点：像素直接取自 msg->data，因此「保存的字节」与「话题上的字节」必然同源同帧，
  // 不存在「又抓了一帧存下来」导致图和元数据对不上的问题。
  void save_frame(const sensor_msgs::msg::Image & msg, bool stamp_from_camera)
  {
    // cv::Mat 只是给 msg->data 套了个头，不复制像素（第 4 个参数是外部数据指针）。
    const int type = (msg.encoding == "mono8") ? CV_8UC1 : CV_8UC3;
    const cv::Mat view(
      static_cast<int>(msg.height), static_cast<int>(msg.width), type,
      const_cast<std::uint8_t *>(msg.data.data()), static_cast<std::size_t>(msg.step));

    if (!cv::imwrite(save_frame_path_, view)) {
      RCLCPP_ERROR(get_logger(), "写图片失败：%s", save_frame_path_.c_str());
      return;
    }

    // 元数据写在同名 .txt 里（把 .png 换成 .txt）。要求里列的每一项都落在这里。
    std::string meta_path = save_frame_path_;
    const auto dot = meta_path.find_last_of('.');
    if (dot != std::string::npos) {
      meta_path = meta_path.substr(0, dot);
    }
    meta_path += ".txt";

    std::ofstream meta(meta_path);
    meta << "topic: " << topic_ << "\n"
         << "message_type: sensor_msgs/msg/Image\n"
         << "resolution: " << msg.width << "x" << msg.height << "\n"
         << "encoding: " << msg.encoding << "\n"
         << "step: " << msg.step << "\n"
         << "is_bigendian: " << (msg.is_bigendian ? 1 : 0) << "\n"
         << "data_bytes: " << msg.data.size() << "\n"
         << "save_format: PNG (lossless)\n"
         << "header.frame_id: " << msg.header.frame_id << "\n"
         << "header.stamp_ns: " << rclcpp::Time(msg.header.stamp).nanoseconds() << "\n"
         << "stamp_source: " << (stamp_from_camera ? "camera(sdk)" : "host(system clock)") << "\n"
         << "publisher_node: " << get_name() << "\n"
         << "source: " << source_->name() << "\n"
         << "source_detail: " << source_->detail() << "\n";
    meta.close();

    RCLCPP_INFO(
      get_logger(),
      "已留样 %s\n  topic=%s  %ux%u  encoding=%s  step=%u  stamp=%lld ns  frame_id=%s  元数据=%s",
      save_frame_path_.c_str(), topic_.c_str(), msg.width, msg.height, msg.encoding.c_str(),
      msg.step,
      static_cast<long long>(rclcpp::Time(msg.header.stamp).nanoseconds()),
      msg.header.frame_id.c_str(), meta_path.c_str());
  }

  void log_stats_if_due()
  {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed = std::chrono::duration<double>(now - last_stats_at_).count();
    if (elapsed < stats_period_s_) {
      return;
    }
    const std::uint64_t pub = published_.load();
    // 实测帧率 = 这段时间窗内成功发布的帧数 / 观测时长。
    // 不要用循环次数或曝光时间的倒数代替 —— 前者会把超时空转算成帧，后者只是单帧积分时间。
    const double fps = static_cast<double>(pub - last_stats_published_) / elapsed;
    RCLCPP_INFO(
      get_logger(), "已发布 %llu 帧，实测 %.1f fps，超时 %llu 次，错误 %llu 次",
      static_cast<unsigned long long>(pub), fps,
      static_cast<unsigned long long>(timeouts_.load()),
      static_cast<unsigned long long>(errors_.load()));
    last_stats_at_ = now;
    last_stats_published_ = pub;
  }

  static int64_t now_ns()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  }

  static std::string join(const std::vector<std::string> & items)
  {
    std::string out;
    for (std::size_t i = 0; i < items.size(); ++i) {
      out += items[i];
      if (i + 1 < items.size()) {
        out += ", ";
      }
    }
    return out;
  }

  // ---- 参数 ----
  std::string topic_;
  std::string frame_id_;
  std::string source_kind_;
  std::string save_frame_path_;
  int timeout_ms_ = 500;
  int save_frame_count_ = 1;
  double stats_period_s_ = 2.0;
  int max_consecutive_errors_ = 20;
  CameraOptions options_;      // 构造函数里填好，start() 直接拿去开相机

  // ---- 运行时状态 ----
  std::unique_ptr<CameraSource> source_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
  std::thread capture_thread_;
  std::atomic<bool> running_{false};
  std::atomic<std::uint64_t> published_{0};
  std::atomic<std::uint64_t> timeouts_{0};
  std::atomic<std::uint64_t> errors_{0};
  std::atomic<int> consecutive_errors_{0};
  std::atomic<int> black_frames_{0};
  int saved_count_ = 0;
  std::chrono::steady_clock::time_point last_stats_at_{std::chrono::steady_clock::now()};
  std::chrono::steady_clock::time_point last_timeout_log_{};
  std::uint64_t last_stats_published_ = 0;
};

}  // namespace itl_camera

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  std::shared_ptr<itl_camera::CameraNode> node;
  try {
    node = std::make_shared<itl_camera::CameraNode>();
  } catch (const std::exception & ex) {
    // 参数非法（例如 encoding 写成 rgb8）在这里就被挡住，不带着错配置去开相机。
    fprintf(stderr, "参数错误：%s\n", ex.what());
    rclcpp::shutdown();
    return 2;
  }

  if (!node->start()) {
    rclcpp::shutdown();
    return 1;   // 打不开相机就退出，让上层脚本能靠返回码发现问题
  }

  // 单线程 executor：取帧在独立线程里做，主线程只负责 spin（参数、日志、Ctrl+C）。
  // rclcpp::spin 收到 SIGINT 后返回，下面 stop() 会关掉相机再退出。
  rclcpp::spin(node);
  node->stop();
  rclcpp::shutdown();
  return 0;
}
