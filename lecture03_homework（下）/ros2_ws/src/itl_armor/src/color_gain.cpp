#include "itl_armor/color_gain.hpp"

#include <stdexcept>
#include <vector>

namespace itl_armor
{

cv::Mat channel_diff_gray(const cv::Mat & bgr, const ColorParams & p)
{
  if (bgr.empty()) {
    throw std::invalid_argument("channel_diff_gray：输入图像为空");
  }
  // 只接受 8 位三通道。CV_8UC3 本身不带「BGR 还是 RGB」的语义（讲义 2.2），
  // 这里约定输入一定是 OpenCV 默认的 BGR 顺序 —— 相机节点发布的 encoding 就是 bgr8。
  if (bgr.type() != CV_8UC3) {
    throw std::invalid_argument("channel_diff_gray：只支持 CV_8UC3（bgr8），收到 type=" +
            std::to_string(bgr.type()));
  }

  // split 出来的顺序是 B、G、R（不是 R、G、B）。
  std::vector<cv::Mat> channels;
  cv::split(bgr, channels);
  const cv::Mat & b = channels[0];
  const cv::Mat & r = channels[2];

  cv::Mat gray;
  // cv::subtract 对 8 位无符号类型做饱和运算：B > R 时 R-B 的结果是 0，不会回绕成 250 左右。
  // 若用 b - r 这种裸表达式，OpenCV 的 Mat 运算符重载同样走 saturate_cast，结果一致；
  // 这里显式写 subtract 是为了让「饱和」这件事在代码里看得见。
  if (p.enemy_color == "red") {
    cv::subtract(r, b, gray);
  } else if (p.enemy_color == "blue") {
    cv::subtract(b, r, gray);
  } else {
    throw std::invalid_argument("channel_diff_gray：enemy_color 只能是 red 或 blue，收到 " +
            p.enemy_color);
  }
  return gray;
}

}  // namespace itl_armor
