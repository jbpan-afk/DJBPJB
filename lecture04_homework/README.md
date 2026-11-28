# 第四讲作业：实时装甲板识别（纯 OpenCV）

一个 ROS 2 C++ 节点：订阅相机原图，用**传统 OpenCV 几何方法**找出装甲板，判定大/小，
把结果整理成一个**带四角点 / 颜色 / 置信度的结构体**发布出去，并发布标注图与
透视校正后的数字 ROI。不训练模型、不做 PnP、不做跟踪。


## 目录

```
lecture04_homework/
├── README.md                        本文件
├── results/                         验证产物（日志 + 证据图 + 矩阵测试图）
│   ├── 01_selftest.log              合成器 7 项几何自检
│   ├── 02_matrix_red.log            红方 42 张几何矩阵
│   ├── 03_matrix_blue.log           蓝方 42 张几何矩阵
│   ├── 04_bench.log                 单帧性能基准
│   ├── 05_robust_{red,blue}.log     ★ 216 张光照矩阵原始日志
│   ├── 05_robust_summary.txt        ★ 按 9 种光照分组的检出率/尺寸判对率
│   ├── 06_ablate_*.log              ★ 消融实验（逐项关掉）
│   ├── 06_ablate.log                ★ 消融结论一行一项
│   ├── 07_node_red_small.yaml       ★ 端到端抓到的真实消息（红/小）
│   ├── 07_node_blue_large.yaml      ★ 端到端抓到的真实消息（蓝/大）
│   ├── 07_node_output.log           ★ 输出契约 10 项断言
│   ├── evidence/                    ★ 流水线四阶段对照图
│   │   ├── ev_large_d10.png         大装甲板 1.0 m
│   │   ├── ev_small_d20.png         小装甲板 2.0 m，yaw 15°
│   │   ├── ev_blue_d15.png          蓝方 1.5 m，yaw 30°
│   │   ├── ev_fail_d40.png          v1 的失败样本（4.0 m，yaw 30°，v2 已修掉）
│   │   └── number/                  透视校正后的数字 ROI
│   └── matrix/                      6 张代表性标注图（完整 84 张的结论在日志里）
├── tools/
│   ├── run_validation.sh            ★ 一键复现 results/ 下全部日志（7 步）
│   ├── gen_matrix.sh                生成 84 张几何矩阵素材（含 yaw 三档）
│   ├── gen_robust.sh                ★ 生成 216 张光照矩阵素材
│   ├── summarize_robust.py          ★ 按光照工况分组统计（尺寸判错算失败）
│   ├── check_node_output.sh         ★ 端到端：起节点、抓消息、验契约
│   ├── check_output_contract.py     ★ 对消息逐条断言（角点顺序/颜色/置信度自洽）
│   ├── make_evidence.sh             重新生成 results/evidence/ 下的对照图
│   └── compose_evidence.py          make_evidence.sh 的拼图工具
└── ros2_ws/src/
    ├── itl_armor_msgs/              ★ 新增：对外输出接口（纯消息包）
    │   ├── msg/Armor.msg            一块板：四角点/颜色/置信度/诊断字段
    │   └── msg/ArmorArray.msg       一帧：板列表 + 分割诊断
    ├── itl_armor/                   检测算法 + 节点
    │   ├── include/itl_armor/
    │   │   ├── types.hpp            数据结构 + 全部可调参数（含实测依据）
    │   │   ├── brightness.hpp       自适应阈值（Gap 策略）
    │   │   ├── light_bar.hpp        灯条过滤（含分项拒因统计）
    │   │   ├── armor.hpp            配对 + 大/小判定
    │   │   ├── observation.hpp      ★ 新增：**对外输出契约**（结构体定义）
    │   │   ├── color_gain.hpp       通道差灰度
    │   │   └── detector.hpp         对外唯一入口（observe / detect / annotate）
    │   ├── src/                     对应实现 + armor_detector_node.cpp
    │   ├── test/
    │   │   ├── make_armor_targets.cpp   合成素材（9 种光照预设）+ 几何自检
    │   │   └── test_detector.cpp        脱离 ROS 调参/批测/性能基准/消融
    │   ├── config/armor.yaml        全部参数缺省值
    │   └── launch/armor.launch.py   相机 + 检测一起拉起
    └── itl_camera/                  第三讲成果（沿用）
        └── config/fastdds_shm.xml   共享内存传输配置
```



