# 自主式六自由度四旋翼无人机仿真系统与自主避障平台

本工程基于 **Ubuntu 22.04** 与 **ROS2 Humble** 开发（核心采用 C++ 构建），实现了一个模块化解耦、全分布式总线架构的四旋翼无人机动力学闭环仿真与高动态自主避障验证平台。

系统整体在节点通信拓扑上实现了完全的解耦异步级联，并手写实现了 **1.0m 有限感知视距模拟** 以及 **2D/3D 不规则密集墙体迷宫过弯测试** 等进阶加分场景。

1. 工程完整目录树与核心源文件映射

本仓库实际代码组织与物理文件目录树如下，各 Package 内部的标准 C++ 结构与核心节点源文件分布如下：

my_drone_sim/
  ├── README.md                 # 本技术参考手册
  ├── src/
  │   ├── drone_dynamics/       # 动力学节点包 (C++)
  │   │   ├── include/          # 动力学头文件目录
  │   │   ├── src/
  │   │   │   └── quadrotor_dynamics_node.cpp   # 核心动力学源码（100Hz刚体积分外推与一阶电机响应）
  │   │   ├── CMakeLists.txt    # 动力学包构建编译脚本
  │   │   └── package.xml       # 动力学包元数据声明与依赖配置文件
  │   │
  │   ├── drone_controller/     # 串级解耦PID控制器包 (C++)
  │   │   ├── include/          # 控制器头文件目录
  │   │   ├── src/
  │   │   │   └── position_controller_node.cpp  # 核心控制器源码（外环限速保护、内环双级串级PID）
  │   │   ├── CMakeLists.txt    # 控制器包构建编译脚本
  │   │   └── package.xml       # 控制器包元数据声明与依赖配置文件
  │   │
  │   ├── drone_map/            # 静态地图服务器包 (C++)
  │   │   ├── include/          # 地图头文件目录
  │   │   ├── src/
  │   │   │   └── map_server_node.cpp           # 核心地图源码（广播 5 个大红色柱体静态障碍拓扑）
  │   │   ├── CMakeLists.txt    # 地图服务器包构建编译脚本
  │   │   └── package.xml       # 地图服务器包元数据声明与依赖配置文件
  │   │
  │   └── drone_planner/        # 受限视距APF路径规划器包 (C++)
  │       ├── include/          # 避障规划器头文件目录
  │       ├── src/
  │       │   └── local_planner_node.cpp        # 核心避障源码（1.0m有限视距雷达、动态APF算法重构）
  │       ├── CMakeLists.txt    # 避障规划器包构建编译脚本
  │       └── package.xml       # 避障规划器包元数据声明与依赖配置文件
  │
  ├── launch/
  │   └── bringup_launch.py     # 全总线异步级联一键启动脚本（级联调起上述4个C++物理节点）
  ├── config/
  │   └── drone.rviz            # 定制化的 RViz2 三维空间全景可视化图元渲染配置文件
  ├── report/
  │   └── report.pdf            # 技术考核评估报告（LaTeX正式编译版本）
  ├── ai_usage.md               # 诚实人机协同/Vibe Coding开发日志
  ├── run_all_experiments.sh    # 一键启动最低验收与加分场景物理仿真的Shell自动化集成脚本
  └── plot_all_curves.py        # 离线自动绘图脚本（自动化高频解构日志并一键生成4张科研量化控制曲线）
  
2. 编译与运行工作流指南

2.1 源码整包编译

在工程根目录 ~/my_drone_sim 下执行以下命令刷新并构建变量：
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

2.2 方案 A：一键式全自动场景验收与仿真（推荐测试方法）

直接拉起自动化集成脚本，系统会自动异步级联调起 4 个 C++ 分布式节点并全自主运行：
chmod +x run_all_experiments.sh
./run_all_experiments.sh

2.3 方案 B：一键全自动指标数据绘图评测
待无人机完成飞行任务并安全悬停锁定后，单独调起数据解构脚本：
python3 plot_all_curves.py

运行结束后，当前目录下会自动导出 4 张高清学术曲线图（包含三轴位置误差图、电机转速状态图、2D平面拓扑航迹图及实时最小安全障距随动图），全方位自证控制随动品质与无碰撞安全性。

3. 系统核心物理参数与安全红线声明

为保证平台在合理调校参数下的物理可解释性，核心限幅与边界红线静态声明如下：
基准与机体坐标系：map 与 base_link 
无人机水平速度硬上限：1.5 m/s（用于阶跃大响应防炸机限速） 
静态柱体障碍物尺寸：共 5 个，物理半径为 0.25m，高度为 2.0m
绝对安全红线间距约束：硬性设定为 0.30 m
高阶实验数据自证指标：本系统在 1.0m 有限机载视距感知下，最终位置悬停误差收敛至 0.221m（大幅优于任务书要求的 0.3m）；全流程录得的绝对最小动态物理障距保持在 0.487m，以卓越的性能安全跨越防护红线。
