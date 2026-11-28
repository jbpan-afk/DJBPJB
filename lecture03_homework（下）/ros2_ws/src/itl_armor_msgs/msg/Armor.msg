# 一块装甲板的观测（检测节点的对外输出）
#
# 字段按重要性排：前面的三项是下游真正需要的，后面的是属性与诊断。
# 设计原则：下游（PnP / 跟踪 / 通信）只依赖这个接口，不依赖检测算法内部的
# LightBar / Armor 结构体。算法内部怎么改，这个接口可以不动。

std_msgs/Header header

# ---- 核心字段 ----
# 装甲板四角点，顺序固定为 左上、右上、右下、左下（顺时针）。
# 用固定长数组 Point32[4]，赋值时必须按顺序填满 4 个。
geometry_msgs/Point32[4] corners

# 颜色类别：0 = unknown，1 = red，2 = blue。
# 这是**实测**结果（在灯条掩膜内部取 BGR 均值算 R−B），不是启动参数抄过来的。
# 过曝到纯白或灯条太暗时会给出 0（测不出），此时 degraded 为 true。
uint8 color

# 置信度 0～1，由五项证据加权求和（见 README「置信度」一节）。
# 下游用它决定「用哪一块板」，而不是「有没有板」。
float32 confidence

# ---- 结构化属性 ----
# 两根灯条各自的四角点，顺序同上。求解位姿时用灯条角点比用整板角点更稳
#（灯条自身发光，边缘比板体清晰）。
geometry_msgs/Point32[4] left_bar_corners
geometry_msgs/Point32[4] right_bar_corners

# 两灯条中心的中点（图像坐标，像素）
geometry_msgs/Point32 center
# 板面朝向：沿「左灯条中心 → 右灯条中心」方向，归一到 [-90, 90) 度
float32 angle_deg
# 大/小装甲板：0 = unknown，1 = small，2 = large
uint8 size_class
# 两灯条中心距（像素）
float32 spacing_px
# 间距 / 平均灯条长度（判大/小的判据，与距离无关）
float32 spacing_ratio
# 平均灯条长度（像素，经灰度半高点重测）
float32 mean_bar_length_px

# ---- 诊断字段（不参与决策）----
# 两根灯条对比度均值（灯条内部 − 周围，灰度级）
float32 bar_contrast
# 实测 R−B 均值（带符号：>0 偏红，<0 偏蓝）
float32 color_rb
# 置信度的五个分量：[几何, 光度, 凸度, 尺寸余量, 空隙]
float32[5] evidence
# 这块板是在哪一档阈值下被切出来的
uint8 threshold_used
# 颜色测不出（过曝 / 欠饱和）时为 true —— 「能定位但认不出颜色」
bool degraded
