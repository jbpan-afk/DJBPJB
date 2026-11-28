# 一帧的全部观测（检测节点每帧发布一条）
#
# 为什么不直接发 vision_msgs/Detection2DArray：那个消息的 bbox 只有「中心 + 轴对齐宽高」，
# 装不下四个角点；而下游求解位姿**只**需要四个角点（板子斜 30° 时轴对齐框会明显大于真实面积，
# 用它反解出的位姿是错的）。所以这里自定义一个消息，把角点带过去。

std_msgs/Header header

# 按置信度从高到低排序，下游取 armors[0] 就是「最可信的那一块」
Armor[] armors

# ---- 这一帧的分割诊断 ----
# 进入配对的灯条数
uint16 light_bar_count
# 基准阈值（第一档）
uint8 threshold_used
# 实际跑了几档阈值（鲁棒性：多档并集）
uint8 passes_run
# 低照度增益倍率（1.0 = 没放大）
float32 gain
# 检测耗时（毫秒），含多档阈值
float32 detect_ms
