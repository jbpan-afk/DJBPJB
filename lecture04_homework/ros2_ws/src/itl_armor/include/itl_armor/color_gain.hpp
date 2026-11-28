// 第一步：颜色 → 灰度。把「敌方灯条」变成亮像素，其它东西尽量压暗。
#pragma once

#include <string>

#include <opencv2/core.hpp>

namespace itl_armor
{

struct ColorParams
{
  // red  → 保留偏红的像素（打红方机器人时用）
  // blue → 保留偏蓝的像素（打蓝方机器人时用）
  std::string enemy_color = "red";
};

// 用 8 位无符号饱和减法算通道差：
//   red : R - B   （cv::subtract 的 saturate 版本，负值截断为 0）
//   blue: B - R
// 讲义 2.2 的四个构造像素正好对应这张表：红色 (30,40,220) 得 190，蓝色 (220,40,30) 得 190，
// 而接近白色 (250,250,255) 只剩 5 —— 这就是「过曝的白色对通道差不敏感」的原因。
//
// 为什么不用 HSV：OpenCV 的 H 是 0～179 的循环量，红色横跨 0 和 179 两端，
// 一个区间盖不住，要拆成两段再合并，多一步就多一个可能出错的地方。
// 而灯条是「自发光」，通道差最直接也最便宜（一次减法，不需要 HSV 转换）。
//
// 返回 CV_8UC1。
cv::Mat channel_diff_gray(const cv::Mat & bgr, const ColorParams & p);

}  // namespace itl_armor
