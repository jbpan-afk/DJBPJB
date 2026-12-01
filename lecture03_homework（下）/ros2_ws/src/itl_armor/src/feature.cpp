#include "itl_armor/feature.hpp"

#include <stdexcept>
#include <vector>

namespace itl_armor
{

namespace
{

// 所有特征函数共用的输入检查。
// 只接受 8 位三通道：CV_8UC3 本身不带「BGR 还是 RGB」的语义，
// 这里约定输入一定是 OpenCV 默认的 BGR 顺序 —— 相机节点发布的 encoding 就是 bgr8。
void require_bgr8(const cv::Mat & bgr, const char * who)
{
  if (bgr.empty()) {
    throw std::invalid_argument(std::string(who) + "：输入图像为空");
  }
  if (bgr.type() != CV_8UC3) {
    throw std::invalid_argument(std::string(who) + "：只支持 CV_8UC3（bgr8），收到 type=" +
            std::to_string(bgr.type()));
  }
}

}  // namespace

cv::Mat luminance_feature(const cv::Mat & bgr)
{
  require_bgr8(bgr, "luminance_feature");

  // split 出来的顺序是 B、G、R（不是 R、G、B）。
  std::vector<cv::Mat> channels;
  cv::split(bgr, channels);

  // 逐像素取三通道最大值。cv::max 的两个参数都必须是同类型同尺寸的 Mat，
  // 所以先 B 与 G 合并，再与 R 合并，两次调用即可。
  // 这个操作与「哪个通道是红」无关，所以即使相机把 RGB 当 BGR 发过来（讲义 6.2 第 1 条
  // 说的那个经典事故），亮度图仍然是**对的** —— 错的只有颜色分类。
  // 换句话说：这一层的鲁棒性比通道差版本更好，因为它不关心通道顺序。
  cv::Mat v;
  cv::max(channels[0], channels[1], v);
  cv::max(v, channels[2], v);
  return v;
}

cv::Mat channel_diff(const cv::Mat & bgr, ArmorColor color)
{
  require_bgr8(bgr, "channel_diff");

  std::vector<cv::Mat> channels;
  cv::split(bgr, channels);
  const cv::Mat & b = channels[0];
  const cv::Mat & r = channels[2];

  cv::Mat diff;
  switch (color) {
    case ArmorColor::Red:
      // cv::subtract 对 8 位无符号类型做饱和运算：B > R 时 R−B 的结果是 0，不会回绕成 250。
      cv::subtract(r, b, diff);
      break;
    case ArmorColor::Blue:
      cv::subtract(b, r, diff);
      break;
    default:
      // Unknown 没有「对应的通道差」，返回全 0 而不是抛异常：
      // 调试时用它画一张「什么都没有」的图，正好能确认颜色分类确实没参与分割。
      diff = cv::Mat::zeros(bgr.size(), CV_8UC1);
      break;
  }
  return diff;
}

}  // namespace itl_armor
