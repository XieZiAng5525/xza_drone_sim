#!/usr/bin/env python3
import os
import numpy as np
import matplotlib.pyplot as plt

# 强迫不使用桌面GUI弹窗，直接后台静默生成图片文件
import matplotlib
matplotlib.use('Agg')

home = os.path.expanduser("~")
data_path = f"{home}/drone_sim_ws/flight_data.txt"
obs_path = f"{home}/drone_sim_ws/obstacles_data.txt"

if not os.path.exists(data_path):
    print("错误：未找到 flight_data.txt 文件！请先完整飞完一次验收实验场景。")
    exit(1)

# 读取定量仿真数据
data = np.loadtxt(data_path, comments='#')
t = data[:, 0]
cx, cy, cz = data[:, 1], data[:, 2], data[:, 3]
tx, ty, tz = data[:, 4], data[:, 5], data[:, 6]
error_dist = data[:, 7]
r0, r1, r2, r3 = data[:, 8], data[:, 9], data[:, 10], data[:, 11]
min_obs_d = data[:, 12]

print("开始全自动构建学术四件套图表...")

# 📈 1. 位置跟踪曲线 (补全图1)
plt.figure(figsize=(7, 4.5))
plt.grid(True, linestyle='--', alpha=0.6)
plt.plot(t, cx, label='Actual X', color='#1f77b4', linewidth=2)
plt.plot(t, tx, label='Target X', color='#1f77b4', linestyle='--', alpha=0.7)
plt.plot(t, cy, label='Actual Y', color='#2ca02c', linewidth=2)
plt.plot(t, ty, label='Target Y', color='#2ca02c', linestyle='--', alpha=0.7)
plt.plot(t, cz, label='Actual Z', color='#9467bd', linewidth=2)
plt.plot(t, tz, label='Target Z', color='#9467bd', linestyle='--', alpha=0.7)
plt.title('Figure 1: 3-Axis Position Tracking Analysis', fontsize=12, fontweight='bold')
plt.xlabel('Time (s)', fontsize=10)
plt.ylabel('Position (m)', fontsize=10)
plt.legend(loc='upper left')
plt.tight_layout()
plt.savefig(f"{home}/drone_sim_ws/curve_1_position_error.png", dpi=300)
plt.close()

# ⚙️ 2. 电机 RPM 曲线
plt.figure(figsize=(7, 4.5))
plt.grid(True, linestyle='--', alpha=0.6)
plt.plot(t, r0, label='Motor 0', alpha=0.85, linewidth=1.5)
plt.plot(t, r1, label='Motor 1', alpha=0.85, linewidth=1.5)
plt.plot(t, r2, label='Motor 2', alpha=0.85, linewidth=1.5)
plt.plot(t, r3, label='Motor 3', alpha=0.85, linewidth=1.5)
plt.title('Figure 2: 4-Channel Motor RPM Dynamics', fontsize=12, fontweight='bold')
plt.xlabel('Time (s)', fontsize=10)
plt.ylabel('Rotation Speed (RPM)', fontsize=10)
plt.legend()
plt.tight_layout()
plt.savefig(f"{home}/drone_sim_ws/curve_2_motor_rpm.png", dpi=300)
plt.close()

# 🗺️ 3. 2D 轨迹平面图
plt.figure(figsize=(6, 6))
plt.grid(True, linestyle='--', alpha=0.6)
plt.plot(cx, cy, label='Actual Path (Green)', color='#2ca02c', linewidth=2.5, zorder=3)
plt.scatter([0, 4], [0, 4], color='blue', s=50, marker='X', label='Start/Goal', zorder=5)

if os.path.exists(obs_path) and os.path.getsize(obs_path) > 0:
    try:
        obs = np.loadtxt(obs_path, comments='#')
        if obs.ndim == 1 and len(obs) > 0: obs = np.array([obs])
        for o in obs:
            circle = plt.Circle((o[0], o[1]), 0.25, color='red', alpha=0.4, label='Obstacle Casing')
            plt.gca().add_patch(circle)
    except:
        pass

handles, labels = plt.gca().get_legend_handles_labels()
by_label = dict(zip(labels, handles))
plt.legend(by_label.values(), by_label.keys())

plt.title('Figure 3: 2D Spatial Trajectory Analysis', fontsize=12, fontweight='bold')
plt.xlabel('X Coordinate (m)', fontsize=10)
plt.ylabel('Y Coordinate (m)', fontsize=10)
plt.xlim(-0.5, 4.5)
plt.ylim(-0.5, 4.5)
plt.gca().set_aspect('equal', adjustable='box')
plt.tight_layout()
plt.savefig(f"{home}/drone_sim_ws/curve_3_trajectory_map.png", dpi=300)
plt.close()

# 🛑 4. 最小障碍物距离曲线
plt.figure(figsize=(7, 4.5))
plt.grid(True, linestyle='--', alpha=0.6)
valid_mask = min_obs_d < 10.0
if np.any(valid_mask):
    plt.plot(t[valid_mask], min_obs_d[valid_mask], label='Min Distance to Obs', color='#ff7f0e', linewidth=2)
plt.axhline(y=0.3, color='r', linestyle='--', label='Safety Red-line (0.3m)')
plt.title('Figure 4: Real-time Minimum Distance to Obstacles', fontsize=12, fontweight='bold')
plt.xlabel('Time (s)', fontsize=10)
plt.ylabel('Distance (m)', fontsize=10)
plt.legend()
plt.tight_layout()
plt.savefig(f"{home}/drone_sim_ws/curve_4_obstacle_distance.png", dpi=300)
plt.close()

print(f"=========================================================")
print(f"🎉 成功！科研级别高清四件套曲线图已【全部】生成完毕！")
print(f"=========================================================")
